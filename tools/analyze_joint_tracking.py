#!/usr/bin/env python3
"""Measure apparent closed-loop tracking offsets from one ROS 2 bag, offline.

Positive offsets compare the current reference with later joint feedback.
The 4 ms grid targets this project's 250 Hz controller. No node is started.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from analyze_control_recording import ORDER, joint_vector, read_bag
from analyze_cycle_trace import NAMES


LAGS_MS = np.arange(-40, 41, 4)
MS = 1_000_000


def ordered_state(message):
    names = message.name
    if (len(set(names)) != len(names) or not set(NAMES).issubset(names)
            or len(message.position) != len(names) or len(message.velocity) != len(names)):
        raise ValueError('Missing, duplicate or incomplete /joint_states channels')
    indices = [names.index(name) for name in NAMES]
    return tuple(values[i] for values in (message.position, message.velocity) for i in indices)


def read_states(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topics.get('/joint_states') != 'sensor_msgs/msg/JointState':
        raise ValueError('Expected /joint_states of type sensor_msgs/msg/JointState')
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/joint_states']))
    while reader.has_next():
        _, payload, _ = reader.read_next()
        msg = deserialize_message(payload, JointState)
        stamp = msg.header.stamp
        yield stamp.sec * 10**9 + stamp.nanosec, ordered_state(msg)


def snapshot(values):
    if values.get('joint_array_order') != ORDER:
        raise ValueError('Unknown diagnostic joint order')
    if (values.get('controller_request_interface_layout') != 'position,velocity,effort,kp,kd'
            or values.get('gait_transition') != 'NONE'
            or any(values.get(k) != 'true' for k in
                   ('estimate_valid', 'communication_ok', 'calibrated', 'wbc_valid'))):
        return None
    valid, kp, kd, q, dq, qr, dqr = (joint_vector(values, key) for key in (
        'joint_feedback_valid', 'controller_request_kp_nm_rad', 'controller_request_kd_nm_s_rad',
        'joint_position_rad', 'joint_velocity_rad_s',
        'controller_request_position_rad', 'controller_request_velocity_rad_s'))
    if (not np.isfinite([valid, kp, kd, q, dq, qr, dqr]).all()
            or (valid < .5).any() or (kp <= 0).any() or (kd <= 0).any()):
        return None
    return tuple(np.concatenate((q, dq))), np.concatenate((qr, dqr))


def score(errors):
    # Consecutive halves keep held-out feedback out of the lag selection.
    cut = len(errors) // 2
    train = np.sqrt(np.mean(errors[:cut] ** 2, axis=0))
    test = np.sqrt(np.mean(errors[cut:] ** 2, axis=0))
    selected = train.argmin(axis=0)
    unique = np.isclose(train, train.min(axis=0), rtol=1e-9, atol=1e-12).sum(axis=0) == 1
    raw = test[LAGS_MS == 0][0]
    shifted = test[selected, np.arange(len(NAMES))]
    report = {
        'train_best_ms': [int(lag) if ok else None for lag, ok in zip(LAGS_MS[selected], unique)],
        'validation_rmse_unshifted': raw.round(7).tolist(),
        'validation_rmse_shifted': [round(float(x), 7) if ok else None for x, ok in zip(shifted, unique)],
    }
    if unique[2::3].all():
        for key, values in [('unshifted', raw), ('shifted', shifted)]:
            report['calves_validation_rmse_' + key] = round(float(np.sqrt(np.mean(values[2::3] ** 2))), 7)
    return report


def analyze(diagnostics, states):
    runs, hardware_ids = [], set()
    total = 0
    previous = None
    active = False
    for stamp, hardware, values in diagnostics:
        hardware_ids.add(hardware)
        if len(hardware_ids) > 1:
            raise ValueError('Multiple hardware IDs in one recording')
        if previous is not None and stamp <= previous:
            raise ValueError('Diagnostic timestamps must increase')
        if previous is None or stamp - previous > 200 * MS:
            active = False
        previous = stamp
        trot = values.get('mode') == 'MPC_TROT'
        total += int(trot)
        sample = snapshot(values) if trot else None
        if sample and not active:
            runs.append([])
        if sample:
            runs[-1].append((stamp, *sample))
        active = sample is not None

    if not hardware_ids:
        raise ValueError('No controller diagnostic samples')
    report = {'hardware_id': hardware_ids.pop(), 'trot_rows': total,
              'valid_trot_rows': sum(map(len, runs)), 'retained_rows': 0}
    if not runs:
        return dict(report, status='no_valid_trot' if total else 'no_trot')

    # Match all 24 feedback values exactly. Exclude repeated states rather
    # than resolving a non-unique match by assuming zero acquisition delay.
    lookup, times, feedback = {}, [], []
    first, last = runs[0][0][0], runs[-1][-1][0]
    for stamp, state in states:
        if not first - 100 * MS <= stamp <= last + 100 * MS:
            continue
        if times and stamp <= times[-1]:
            raise ValueError('JointState header timestamps must increase')
        lookup[state] = None if state in lookup else len(times)
        times.append(stamp)
        feedback.append(state)
    if not times:
        return dict(report, status='no_overlapping_feedback')
    times, feedback = np.asarray(times), np.asarray(feedback)
    errors = []
    matched = 0
    for run in runs:
        for stamp, state, target in run:
            index = lookup.get(state)
            if index is None or abs(times[index] - stamp) > MS:
                continue
            matched += 1
            if min(stamp - run[0][0], run[-1][0] - stamp) <= 100 * MS:
                continue
            # Use the same samples at all offsets. No interpolation through
            # a missed frame, mode change or invalid feedback.
            query = times[index] + LAGS_MS * MS
            right = np.searchsorted(times, query).clip(1, len(times) - 1)
            nearer_left = abs(times[right-1] - query) < abs(times[right] - query)
            indices = right - nearer_left
            values = feedback[indices]
            # /joint_states omits the valid bits. Conservatively skip a
            # simultaneous q=dq=0 for the same motor slot on all four legs.
            zero_group = (values.reshape(len(query), 8, 3) == 0).all(axis=1).any()
            if (np.max(abs(times[indices] - query)) > MS or not np.isfinite(values).all()
                    or zero_group):
                continue
            errors.append(values - target)
    report.update(unique_pairs=matched, retained_rows=len(errors))
    # At roughly 10 Hz diagnostics, allow at least five samples per half.
    if len(errors) < 10:
        return dict(report, status='insufficient_samples')
    errors = np.asarray(errors)
    return dict(report, status='ok', order=NAMES, lag_grid_ms=LAGS_MS.tolist(),
                train_rows=len(errors)//2, validation_rows=len(errors)-len(errors)//2,
                position_rad=score(errors[:, :, :12]), velocity_rad_s=score(errors[:, :, 12:]),
                scope='Positive lag compares a reference to later feedback. First half selects per-joint '
                      'offsets, second half scores them. Null means tied training minima. Closed-loop '
                      'tracking offsets include dynamics and filtering, not a pure motor or bus delay.')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('bag', type=Path, help='ROS 2 bag directory containing metadata.yaml')
    cli.add_argument('--output', type=Path, help='Optional .json outside the input bag')
    args = cli.parse_args()
    if not (args.bag / 'metadata.yaml').is_file():
        cli.error('Expected a bag directory with metadata.yaml')
    if args.output and (args.output.suffix != '.json' or args.output.resolve().is_relative_to(args.bag.resolve())):
        cli.error('Choose an output .json outside the input bag')
    try:
        result = analyze(read_bag(args.bag), read_states(args.bag))
        text = json.dumps(result, indent=2, allow_nan=False)
        if args.output:
            args.output.write_text(text + '\n', encoding='utf-8')
        else:
            print(text)
    except (ValueError, OSError, RuntimeError, TypeError, ImportError) as error:
        cli.error(str(error))


if __name__ == '__main__':
    main()
