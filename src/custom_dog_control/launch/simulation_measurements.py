"""Prepare deterministic correlated sensor blocks for an isolated Fortress run."""
from pathlib import Path
import numpy as np


IMU_FIELDS = ('gyro_rad_s', 'accel_mps2', 'ahrs_body_rotvec_rad', 'ahrs_update')
MOTOR_FIELDS = ('joint_order', 'motor_window', 'q_rad', 'dq_rad_s',
                'previous_parse_to_sdk_ms', 'trot_bout')


def imu_stream(data, check_quiet=False):
    if not all(name in data for name in IMU_FIELDS):
        raise ValueError('missing IMU measurements')
    gyro, accel, attitude, update = (data[name] for name in IMU_FIELDS)
    n = gyro.shape[0] if gyro.ndim else 0
    if (n < 128 or n % 2 or any(v.shape != (n, 3) or v.dtype.kind not in 'fiu'
                               or not np.isfinite(v).all() for v in (gyro, accel, attitude))
            or not np.array_equal(update, np.arange(n) % 2 == 0)
            or not np.array_equal(attitude[::2], attitude[1::2])):
        raise ValueError('invalid 400 Hz IMU / paired 200 Hz AHRS measurements')
    # Screen for obvious movement, not a certificate that the robot was at rest.
    # The exporter also checks absolute gyro and gravity before mean removal.
    if check_quiet:
        for field, values, limit in zip(IMU_FIELDS, (gyro, accel, attitude), (.05, .30, .01)):
            if np.linalg.norm(values, axis=1).max() > limit:
                raise ValueError(f'nonstationary IMU window: excessive {field} residual')
    return np.c_[gyro, accel, attitude]


def prepare(path, directory, scenario, seed, samples=65536):
    # Preserve synchronization within each sensor. Calibration windows for
    # encoders and IMU were acquired separately and have independent origins.
    if scenario not in ('clean', 'imu', 'joints', 'timing', 'combined', 'jump'):
        raise ValueError('unknown simulation measurement scenario')
    if samples <= 0:
        raise ValueError('need at least one simulation sample')
    rng = np.random.default_rng(seed)

    def blocks(groups, count, width):
        valid = [np.arange(a, b-width+1) for a, b in groups if b-a >= width]
        if not valid:
            raise ValueError(f'need a continuous block of at least {width} samples')
        available = np.concatenate(valid)
        starts = rng.choice(available, (count+width-1)//width)
        return (starts[:,None] + np.arange(width)).ravel()[:count]

    def segments(labels):
        edges = np.r_[0, np.flatnonzero(labels[1:] != labels[:-1])+1, len(labels)]
        return list(zip(edges, edges[1:]))

    with np.load(path, allow_pickle=False) as z:
        imu_only = set(z.files) == set(IMU_FIELDS)
        if imu_only and scenario not in ('clean', 'imu'):
            raise ValueError('IMU-only file supports only clean or imu; no motor measurements')
        imu = imu_stream(z, check_quiet=imu_only)
        # Fortress always reads a fixed-width file in replay mode. Zeros
        # disable additive motor errors and retain the configured delay.
        motor_rows = np.zeros((samples, 25), dtype='=f8')
        if not imu_only:
            if not set(MOTOR_FIELDS).issubset(z.files):
                raise ValueError('incomplete motor measurements')
            names = [f'{leg}_{joint}_joint' for leg in ('FR','FL','RR','RL')
                     for joint in ('hip','thigh','calf')]
            if z['joint_order'].tolist() != names:
                raise ValueError('wrong joint order')
            q, dq, windows = z['q_rad'], z['dq_rad_s'], z['motor_window']
            delays, bouts = z['previous_parse_to_sdk_ms'], z['trot_bout']
            if (windows.ndim != 1 or bouts.ndim != 1 or len(bouts) < 128 or len(windows) < 64
                    or q.shape != (len(windows), 12) or dq.shape != q.shape
                    or delays.shape != (len(bouts), 12)
                    or not all(v.dtype.kind in 'fiu' and np.isfinite(v).all()
                               for v in (q, dq, delays, windows, bouts))
                    or np.min(delays) <= 0 or np.max(delays) > 50):
                raise ValueError('invalid measurement stream')
            # Preserve the historical RNG sequence for every complete capture,
            # including clean/imu runs that ultimately mask out both draws.
            rows = blocks(segments(windows), samples, 64)
            timings = blocks(segments(bouts), samples, 128)
            if scenario in ('timing', 'combined'):
                # Latest motor in one 12-axis transaction, not the sum of waits.
                motor_rows[:, 0] = delays[timings].max(axis=1)
            if scenario in ('joints', 'combined'):
                motor_rows[:, 1:13], motor_rows[:, 13:] = q[rows], dq[rows]
        if scenario not in ('imu', 'combined'):
            imu.fill(0.)
        pairs = blocks([(0, len(imu)//2)], samples, 64)
        imu_rows = np.stack((2*pairs, 2*pairs+1), axis=1).ravel()
        directory = Path(directory)
        motor_rows.tofile(directory/'motors.bin')
        np.save(directory/'imu.npy', imu[imu_rows])
