#!/usr/bin/env python3
"""Fit symmetric moving friction from a calibrated ROS 2 bench bag (offline).

The selected sensor_msgs/msg/JointState topic must contain synchronized joint-side
velocity (rad/s) and signed torque required to overcome drivetrain loss (N m).
Use an independently calibrated torque measurement, unloaded constant-velocity
travel, and a horizontal plane of motion or previously subtracted gravity and
fixture load. Raw SDK effort, walking data, and simulator requests are unsuitable.
Collect two sweeps, each with at least two distinct positive and negative speeds.
"""
import argparse
import json
from pathlib import Path

import numpy as np


CALVES = tuple(f'{leg}_calf_joint' for leg in ('FR', 'FL', 'RR', 'RL'))


def read_bench(bag, topic):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    import rosbag2_py

    if not (bag / 'metadata.yaml').is_file():
        raise ValueError(f'{bag}: expected ROS 2 bag directory with metadata.yaml')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic == '/joint_states' and '/nmpc_wbc_controller/diagnostics' in topics:
        raise ValueError('Production /joint_states effort is uncalibrated. Select the independently measured bench signal.')
    if topics.get(topic) != 'sensor_msgs/msg/JointState':
        raise ValueError(f'{bag}: missing {topic} of type sensor_msgs/msg/JointState')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    records = {name: [] for name in CALVES}
    while reader.has_next():
        _, payload, _ = reader.read_next()
        msg = deserialize_message(payload, JointState)
        if len(msg.name) != len(set(msg.name)) or not len(msg.name) == len(msg.effort) == len(msg.velocity):
            raise ValueError('Expected one joint-side effort and velocity per unique joint name.')
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for name, v, tau in zip(msg.name, msg.velocity, msg.effort):
            if name in records:
                records[name].append((stamp, v, tau))
    return records


def plateaus(records, min_duration, max_acceleration):
    """One equally weighted median per uninterrupted, nearly constant-speed segment."""
    if not records:
        return []
    values = np.asarray(records)
    times, speeds, torque = values.T
    if np.any(np.diff(times) <= 0):
        raise ValueError('Non-increasing joint header timestamps; analyze one continuous recording.')
    good = np.isfinite(speeds) & np.isfinite(torque) & (np.abs(speeds) >= 0.1)
    segments = []
    first = 0
    while first < len(values):
        if not good[first]:
            first += 1
            continue
        last = first + 1
        while (last < len(values) and good[last] and times[last]-times[last-1] <= 0.1
               and abs(speeds[last] - speeds[first]) <= 0.08 * abs(speeds[first])):
            last += 1
        length = last - first
        duration = times[last-1] - times[first]
        if length >= 8 and duration >= min_duration:
            edge = max(1, length // 4)
            accel = ((np.median(speeds[last-edge:last]) - np.median(speeds[first:first+edge])) /
                     (np.median(times[last-edge:last]) - np.median(times[first:first+edge])))
            if abs(accel) <= max_acceleration:
                core = slice(first+edge, last-edge)
                segments.append((float(np.median(speeds[core])), float(np.median(torque[core]))))
        first = last
    return segments


def design(segments):
    if not segments:
        raise ValueError('No usable constant-speed segments.')
    v, effort = np.array(segments).T
    for direction in (-1, 1):
        speeds = direction * v[direction*v > 0]
        if len(speeds) < 2 or max(speeds) < 1.5 * min(speeds):
            raise ValueError('Each sweep needs at least two steady speed magnitudes separated by 1.5x in each direction.')
    return np.column_stack((np.sign(v), v)), effort


def estimate(train, held, max_error):
    """Fit drive torque = Fc sign(v) + B v. The passive load has opposite sign."""
    x, torque = design(train)
    xh, th = design(held)
    coefficients, _, rank, _ = np.linalg.lstsq(x, torque, rcond=None)
    rounding = 32 * np.finfo(float).eps * max(1.0, float(np.max(np.abs(coefficients))))
    if rank < 2 or np.any(coefficients < -rounding):
        raise ValueError('Unidentifiable or negative coefficient; check torque sign, loads and calibration.')
    coefficients = np.maximum(coefficients, 0.0)
    train_rmse = float(np.sqrt(np.mean((x @ coefficients - torque)**2)))
    held_rmse = float(np.sqrt(np.mean((xh @ coefficients - th)**2)))
    result = {'training_plateaus': len(train), 'heldout_plateaus': len(held),
              'training_speed_range_rad_s': [float(min(x[:, 1])), float(max(x[:, 1]))],
              'train_rmse_nm': train_rmse, 'heldout_rmse_nm': held_rmse,
              'heldout_mean_residual_nm_by_direction': {
                  name: float(np.mean((th - xh @ coefficients)[xh[:, 0] == sign]))
                  for name, sign in [('positive', 1), ('negative', -1)]}}
    if max(train_rmse, held_rmse) > max_error:
        return dict(result, status='rejected', reason='RMSE exceeded the selected tolerance.')
    return dict(result, status='fit', Fc_nm=float(coefficients[0]),
                B_nm_s_per_rad=float(coefficients[1]))


def analyze(args):
    if not args.calibration_note.strip():
        raise ValueError('Document the independent torque calibration and how external loads/gravity were removed.')
    options = (args.min_duration, args.max_acceleration, args.max_rmse_nm)
    if not all(np.isfinite(x) and x > 0 for x in options):
        raise ValueError('Duration, acceleration tolerance and RMSE tolerance must be positive and finite.')
    if args.validation_bag and args.validation_bag.resolve() == args.bag.resolve():
        raise ValueError('Use separate bags, or omit --validation-bag for a chronological split.')
    training = read_bench(args.bag, args.topic)
    validation = read_bench(args.validation_bag, args.topic) if args.validation_bag else None
    results = {}
    for name in CALVES:
        segments = plateaus(training[name], *options[:2])
        if validation is None:
            cut = len(segments) // 2
            train, held = segments[:cut], segments[cut:]
        else:
            train, held = segments, plateaus(validation[name], *options[:2])
        try:
            results[name] = estimate(train, held, args.max_rmse_nm)
        except ValueError as error:
            results[name] = {'status': 'unavailable', 'reason': str(error),
                             'training_plateaus': len(train), 'heldout_plateaus': len(held)}
    return {'model': 'joint-side drive torque required to overcome friction = Fc*sign(dq) + B*dq',
            'scope': 'Steady moving friction; excludes breakaway, backlash, temperature/load dependence. RMSE over equally weighted plateau medians.',
            'topic': args.topic, 'training_bag': str(args.bag), 'calibration_note': args.calibration_note,
            'validation': str(args.validation_bag) if args.validation_bag else 'chronological half of whole plateaus',
            'min_plateau_s': args.min_duration, 'max_plateau_acceleration_rad_s2': args.max_acceleration,
            'max_rmse_nm': args.max_rmse_nm, 'joints': results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--topic', required=True, help='purpose-recorded, calibrated JointState topic')
    parser.add_argument('--calibration-note', required=True, help='independent torque calibration, gravity/load removal and bench conditions')
    parser.add_argument('--validation-bag', type=Path, help='separate validation sweep (default: split complete plateaus chronologically)')
    parser.add_argument('--min-duration', type=float, default=0.35, help='minimum plateau duration in seconds')
    parser.add_argument('--max-acceleration', type=float, default=0.1, help='maximum plateau speed drift in rad/s²')
    parser.add_argument('--max-rmse-nm', type=float, default=0.2, help='train/hold-out RMSE tolerance in N·m; set from sensor accuracy and experiment')
    parser.add_argument('--output', type=Path, help='JSON report (default: stdout)')
    args = parser.parse_args()
    if args.output and (args.output.suffix != '.json' or any(
            bag and args.output.resolve().is_relative_to(bag.resolve())
            for bag in (args.bag, args.validation_bag))):
        parser.error('Write the .json report outside the input bag directories.')
    try:
        report = analyze(args)
        body = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(body + '\n', encoding='utf-8')
        else:
            print(body)
    except (ImportError, OSError, RuntimeError, ValueError) as error:
        parser.exit(2, f'{error}\n')
    if not any(j['status'] == 'fit' for j in report['joints'].values()):
        parser.exit(1, 'No joint has a validated fit. See the per-joint report.\n')


if __name__ == '__main__':
    main()
