#!/usr/bin/env python3
"""Build correlated Fortress residuals from selected stationary windows and Trot IO.

Times are absolute ROS ns, half-open. IMU windows use receipt time in the SQLite
bag. Motor windows use hardware manager time. Choose mechanically quiet windows
independently. With --imu-only, specify BAG OUT --imu-ns START END and no trace.
No force sensor, actuator identification or motion is assumed.
"""
import argparse
from contextlib import closing
from pathlib import Path
import runpy
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from scipy.signal import detrend
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu
from std_msgs.msg import Int64MultiArray

from analyze_cycle_trace import NAMES, parse_file, _CRC_TABLE


_REPLAY = Path(__file__).resolve().parents[1] / 'src/custom_dog_control/launch/simulation_measurements.py'
imu_stream = runpy.run_path(str(_REPLAY))['imu_stream']


def _continuity(db, receipts, stamps):
    # /imu uses the cached AHRS stamp. Host jitter can compress one period
    # and stretch the next. Bound both gaps and drift across the entire window.
    for times, period in ((receipts, 2_500_000), (stamps[::2], 5_000_000)):
        dt = np.diff(times)
        phase = times - period * np.arange(len(times))
        if (np.any(dt <= 0) or np.ptp(phase) >= 5_000_000
                or (period == 5_000_000 and not 4_500_000 <= np.median(dt) <= 5_500_000)):
            raise ValueError('discontinuous 400 Hz IMU / 200 Hz AHRS host timestamps')
    # Older bags have no device clock. Where available, join by the exact
    # cached AHRS stamp. The timing record can precede the first /imu receipt.
    topic = db.execute("""SELECT id FROM topics WHERE name='/imu/timing'
                          AND type='std_msgs/msg/Int64MultiArray'""").fetchone()
    if topic is None:
        return
    records = []
    query = """SELECT data FROM messages WHERE topic_id=? AND timestamp BETWEEN ? AND ?
               ORDER BY timestamp, id"""
    limits = (topic[0], int(receipts[0])-10_000_000, int(receipts[-1])+10_000_000)
    for data, in db.execute(query, limits):
        values = deserialize_message(data, Int64MultiArray).data
        if len(values) != 5:
            raise ValueError('invalid /imu/timing record')
        if stamps[0] <= values[3] <= stamps[-1]:
            records.append(values)
    if len(records) != len(stamps):
        raise ValueError('incomplete /imu/timing history')
    raw, ahrs, received, cached, published = np.asarray(records, dtype=np.int64).T
    if (not np.array_equal(cached, stamps) or not np.array_equal(ahrs[::2], ahrs[1::2])
            or np.any(np.diff(received) <= 0) or np.any(received < cached) or np.any(published < received)
            or np.any(np.abs(np.diff(raw) - 2500) > 250)
            or np.any(np.abs(np.diff(ahrs[::2]) - 5000) > 500)):
        raise ValueError('discontinuous /imu/timing device samples or mismatched AHRS updates')


def inertial(bag, interval):
    samples, stamps, receipts = [], [], []
    with closing(sqlite3.connect(bag.resolve().as_uri() + '?mode=ro', uri=True)) as db:
        query = """SELECT m.timestamp, m.data FROM messages m JOIN topics t ON m.topic_id=t.id
                   WHERE t.name='/imu' AND t.type='sensor_msgs/msg/Imu'
                   AND m.timestamp>=? AND m.timestamp<? ORDER BY m.timestamp, m.id"""
        frame = None
        for receipt, data in db.execute(query, interval):
            m = deserialize_message(data, Imu)
            if frame is None:
                frame = m.header.frame_id
            if (m.header.frame_id != frame or not 0 <= m.header.stamp.nanosec < 10**9
                    or min(m.orientation_covariance[0], m.angular_velocity_covariance[0],
                           m.linear_acceleration_covariance[0]) < 0):
                raise ValueError('inconsistent or unavailable IMU measurements')
            w, a, q = m.angular_velocity, m.linear_acceleration, m.orientation
            receipts.append(receipt)
            stamps.append(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
            samples.append([w.x,w.y,w.z, a.x,a.y,a.z, q.x,q.y,q.z,q.w])
        if len(samples) < 128:
            raise ValueError('too few valid IMU samples')
        # Trim only the two possible half-pairs at the window edges.
        start = int(stamps[0] != stamps[1])
        stop = len(samples) - (len(samples) - start) % 2
        if stamps[0] > stamps[1] or (stop < len(samples) and stamps[-1] <= stamps[-2]):
            raise ValueError('invalid IMU window edge')
        s = np.asarray(samples[start:stop])
        stamps = np.asarray(stamps[start:stop], dtype=np.int64)
        if (len(s) < 128 or not np.isfinite(s).all() or stamps[0] <= 0
                or not np.array_equal(stamps[::2], stamps[1::2])
                or not np.array_equal(s[::2,6:], s[1::2,6:])
                or np.any(np.abs(np.linalg.norm(s[:,6:], axis=1) - 1.) > .01)):
            raise ValueError('expected contiguous 400 Hz IMU with paired 200 Hz AHRS')
        _continuity(db, np.asarray(receipts[start:stop], dtype=np.int64), stamps)
    rotation = Rotation.from_quat(s[:,6:])
    mean = s[:,:6].mean(axis=0)
    if np.linalg.norm(mean[:3]) > .03 or abs(np.linalg.norm(mean[3:]) - 9.81) > .60:
        raise ValueError('nonstationary IMU window: mean angular rate or gravity out of range')
    s[:,:6] -= mean
    result = dict(gyro_rad_s=s[:,:3], accel_mps2=s[:,3:6],
                  ahrs_body_rotvec_rad=(rotation.mean().inv()*rotation).as_rotvec(),
                  ahrs_update=np.arange(len(s)) % 2 == 0)
    imu_stream(result, check_quiet=True)
    return result


def field(raw, start, dtype):
    return np.ascontiguousarray(raw[...,start:start+np.dtype(dtype).itemsize]).view(dtype)[...,0]


def valid_crc(raw):
    table = np.array(_CRC_TABLE, dtype=np.uint16)
    state = np.zeros(raw.shape[:2], dtype=np.uint16)
    for i in range(raw.shape[-1]-2):
        state = (state >> 8) ^ table[(state ^ raw[...,i]) & 255]
    return state == field(raw, raw.shape[-1]-2, '<u2')


def actuator(trace, intervals):
    def load(name):
        files = sorted(trace.glob(name+'.*.bin'))
        if not files:
            raise ValueError(f'missing {name} capture')
        return np.concatenate([parse_file(f)[0] for f in files])

    h, c = load('hardware'), load('controller')
    if np.any(h['read_sequence'][1:] <= h['read_sequence'][:-1]) or np.any(c['end_ns'][1:] <= c['end_ns'][:-1]):
        raise ValueError('nonmonotonic controller or hardware history')
    first = h['sdk']['rounds'][:,0]
    m = first['motors']
    tx, rx = m['tx'], m['rx']
    mode = (tx[...,2] >> 4) & 7
    valid = ((h['sdk']['round_count'] == 1) & (m['flags'] == 1023).all(1)
             & (h['after_feedback']['valid'] == 1).all(1) & valid_crc(tx).all(1) & valid_crc(rx).all(1)
             & ((tx[...,2] & 15) == np.arange(12)%3).all(1)
             & ((rx[...,2] & 15) == np.arange(12)%3).all(1)
             & (((rx[...,2] >> 4) & 7) == mode).all(1) & ((rx[...,12] & 7) == 0).all(1))
    windows, groups = [], []
    for label, (begin, end) in enumerate(intervals):
        ids = np.flatnonzero((h['manager_time_ns'] >= begin) & (h['manager_time_ns'] < end))
        if (len(ids) < 64 or not valid[ids].all() or mode[ids].any() or tx[ids,:,3:15].any()
                or np.any(np.diff(h['read_sequence'][ids]) != 1)):
            raise ValueError(f'motor window {label} needs 64+ consecutive valid all-zero mode 0 rounds')
        scale = m['direction'][ids] / m['gear'][ids]
        q = field(rx[ids], 7, '<i4') * (6.2832 / 32768) * scale - m['calibration_offset'][ids]
        dq = field(rx[ids], 5, '<i2') * (6.2832 / 256) * scale
        windows.append(detrend(np.c_[q,dq], axis=0))
        groups.append(np.full(len(ids), label))
    joint = np.concatenate(windows)
    write = h['source_write_steady_ns']
    source = np.searchsorted(c['end_ns'], write, side='right') - 1
    selected = (valid & np.r_[False, valid[:-1]] & (first['kind'] == 1) & (mode == 1).all(1)
                & (source >= 0) & (c['mode'][source] == 4)
                & np.r_[False, np.diff(h['read_sequence']) == 1])
    ids = np.flatnonzero(selected)
    for key in c['output_command'].dtype.names:
        if not np.array_equal(h['requested_command'][key][ids], c['output_command'][key][source[ids]]):
            raise ValueError('controller-to-next-read association failed')
    sent = m['sdk_start_ns'][ids].astype(np.int64)
    age = (sent - m['parsed_ns'][ids-1].astype(np.int64))*1e-6
    wait = (sent - write[ids,None].astype(np.int64))*1e-6
    if len(ids) < 128 or np.min(age) <= 0 or np.max(age) > 50 or np.min(wait) <= 0:
        raise ValueError('insufficient or out-of-range Trot timing samples')
    bouts = np.cumsum(np.r_[True, np.diff(ids) != 1])
    if np.bincount(bouts).max() < 128:
        raise ValueError('need at least one contiguous 128-frame Trot bout')
    return dict(joint_order=NAMES, motor_window=np.concatenate(groups), q_rad=joint[:,:12],
                dq_rad_s=joint[:,12:], previous_parse_to_sdk_ms=age, write_to_sdk_ms=wait, trot_bout=bouts)


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('bag', type=Path)
    cli.add_argument('trace_dir', type=Path, nargs='?')
    cli.add_argument('out', type=Path)
    cli.add_argument('--imu-only', action='store_true', help='export only IMU residuals for clean/imu runs')
    cli.add_argument('--imu-ns', nargs=2, type=int, required=True)
    cli.add_argument('--motor-ns', nargs=2, type=int, action='append')
    args = cli.parse_args(argv)
    if args.imu_only:
        if args.trace_dir is not None or args.motor_ns:
            cli.error('--imu-only takes no trace_dir or --motor-ns')
    elif args.trace_dir is None or not args.motor_ns:
        cli.error('full export requires trace_dir and --motor-ns; otherwise specify --imu-only')
    imu = inertial(args.bag, args.imu_ns)
    motors = {} if args.imu_only else actuator(args.trace_dir, args.motor_ns)
    with args.out.open('xb') as output:
        np.savez_compressed(output, **imu, **motors)
    if args.imu_only:
        print('IMU-only rows', len(imu['gyro_rad_s']), '(no motor measurements)')
    else:
        print('IMU, quiet motor and Trot rows', len(imu['gyro_rad_s']), len(motors['q_rad']), len(motors['trot_bout']))


if __name__ == '__main__':
    main()
