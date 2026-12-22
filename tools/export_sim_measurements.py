#!/usr/bin/env python3
"""Build correlated Fortress residuals from selected stationary windows and Trot IO.

Times are absolute ROS ns, half-open. IMU windows use receipt time in the SQLite
bag. Motor windows use hardware manager time. Choose mechanically quiet windows
independently. No force sensor, actuator identification or motion is assumed.
"""
import argparse
from contextlib import closing
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from scipy.signal import detrend
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu

from analyze_cycle_trace import NAMES, parse_file, _CRC_TABLE


def inertial(bag, interval):
    samples, stamps = [], []
    with closing(sqlite3.connect(bag.resolve().as_uri() + '?mode=ro', uri=True)) as db:
        query = """SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id
                   WHERE t.name='/imu' AND t.type='sensor_msgs/msg/Imu'
                   AND m.timestamp>=? AND m.timestamp<? ORDER BY m.timestamp, m.id"""
        for data, in db.execute(query, interval):
            m = deserialize_message(data, Imu)
            w, a, q = m.angular_velocity, m.linear_acceleration, m.orientation
            stamps.append(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
            samples.append([w.x,w.y,w.z, a.x,a.y,a.z, q.x,q.y,q.z,q.w])
    s = np.array(samples)
    if len(s) < 128 or not np.isfinite(s).all():
        raise ValueError('too few valid IMU samples')
    # The first and last cached attitude may straddle the window edges.
    if stamps[0] != stamps[1]:
        stamps, s = stamps[1:], s[1:]
    if len(s) % 2:
        stamps, s = stamps[:-1], s[:-1]
    if (len(s) < 128 or not np.array_equal(stamps[::2], stamps[1::2])
            or not np.array_equal(s[::2,6:], s[1::2,6:]) or np.any(np.diff(stamps[::2]) <= 0)
            or not 4.5e6 <= np.median(np.diff(stamps[::2])) <= 5.5e6):
        raise ValueError('expected contiguous 400 Hz IMU with paired 200 Hz AHRS')
    rotation = Rotation.from_quat(s[:,6:])
    s[:,:6] -= s[:,:6].mean(axis=0)
    return dict(gyro_rad_s=s[:,:3], accel_mps2=s[:,3:6],
                ahrs_body_rotvec_rad=(rotation.mean().inv()*rotation).as_rotvec(),
                ahrs_update=np.arange(len(s)) % 2 == 0)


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


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('bag', type=Path)
    cli.add_argument('trace_dir', type=Path)
    cli.add_argument('out', type=Path)
    cli.add_argument('--imu-ns', nargs=2, type=int, required=True)
    cli.add_argument('--motor-ns', nargs=2, type=int, action='append', required=True)
    args = cli.parse_args()
    imu = inertial(args.bag, args.imu_ns)
    motors = actuator(args.trace_dir, args.motor_ns)
    with args.out.open('xb') as output:
        np.savez_compressed(output, **imu, **motors)
    print('IMU, quiet motor and Trot rows', len(imu['gyro_rad_s']), len(motors['q_rad']), len(motors['trot_bout']))
