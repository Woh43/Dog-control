"""Prepare deterministic correlated sensor blocks for an isolated Fortress run."""
from pathlib import Path
import numpy as np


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
        names = [f'{leg}_{joint}_joint' for leg in ('FR','FL','RR','RL')
                 for joint in ('hip','thigh','calf')]
        if z['joint_order'].tolist() != names:
            raise ValueError('wrong joint order')
        joint = np.c_[z['q_rad'], z['dq_rad_s']]
        delays = z['previous_parse_to_sdk_ms']
        imu = np.c_[z['gyro_rad_s'], z['accel_mps2'], z['ahrs_body_rotvec_rad']]
        if (len(delays) < 128 or len(imu) < 128 or len(joint) < 64
                or joint.shape != (len(z['motor_window']),24) or delays.shape != (len(z['trot_bout']),12)
                or imu.shape[1] != 9 or len(imu)%2 or not np.isfinite(imu).all()
                or not np.isfinite(joint).all() or not np.isfinite(delays).all()
                or np.min(delays) < 0 or np.max(delays) > 50
                or not np.array_equal(z['ahrs_update'], np.arange(len(imu))%2 == 0)):
            raise ValueError('invalid measurement stream')
        rows = blocks(segments(z['motor_window']), samples, 64)
        timings = blocks(segments(z['trot_bout']), samples, 128)
        # A command is one 12-axis transaction in this model. Use the latest
        # motor as the conservative delivery phase, not the sum of two waits.
        delay = delays[timings].max(axis=1) if scenario in ('timing','combined') else np.zeros(samples)
        if scenario not in ('joints','combined'):
            joint.fill(0.)
        if scenario not in ('imu','combined'):
            imu.fill(0.)
        pairs = blocks([(0,len(imu)//2)], samples, 64)
        imu_rows = np.stack((2*pairs,2*pairs+1),axis=1).ravel()
        directory = Path(directory)
        # Native double rows are private to this launch, consumed on this host.
        np.c_[delay, joint[rows]].astype('=f8').tofile(directory/'motors.bin')
        np.save(directory/'imu.npy', imu[imu_rows])
