#!/usr/bin/env python3
"""Summarize retained NMPC/WBC diagnostics from a JSONL log or a ROS 2 bag.

Use a recording from one launch. For rotated JSONL logs pass the initial file;
its retained .partNNNNNN siblings are read automatically. For a bag pass its
directory containing metadata.yaml. Only bag decoding needs a sourced ROS 2
environment. This tool never starts a ROS node or opens a hardware interface.
"""
import argparse
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path
import re

import numpy as np

from analyze_cycle_trace import NAMES, finite_json, per_joint, stats


TOPIC = '/nmpc_wbc_controller/diagnostics'
STATUS = 'custom_dog_control/nmpc_wbc'
ORDER = 'FR,FL,RR,RL; each hip,thigh,calf'
ACTIVE = {'STAND_UP', 'MPC_STANCE', 'MPC_TROT'}


def latest_recording():
    """Look only in this project's default recorded-bag and ROS launch-log locations."""
    roots = [Path(__file__).resolve().parents[1] / 'log/rosbag/latest',
             Path.home() / '.ros/custom_dog/rosbag/latest']
    if os.environ.get('CUSTOM_DOG_ROSBAG_DIR'):
        roots.append(Path(os.environ['CUSTOM_DOG_ROSBAG_DIR']).expanduser())
    candidates = []
    for root in roots:
        metadata = root / 'bag/metadata.yaml'
        if metadata.is_file():
            candidates.append((metadata.stat().st_mtime_ns, metadata.parent))
    ros_home = Path(os.environ.get('ROS_HOME') or Path.home() / '.ros')
    log_dir = Path(os.environ.get('ROS_LOG_DIR') or ros_home / 'log')
    for pattern in ('control-diagnostics.jsonl', '*/control-diagnostics.jsonl'):
        for initial in log_dir.glob(pattern):
            modified = max(p.stat().st_mtime_ns for _, p in jsonl_segments(initial))
            candidates.append((modified, initial))
    if not candidates:
        raise ValueError('No saved dog recording found in the default bag or launch-log directories. '
                         'Pass a bag directory or control-diagnostics.jsonl from a saved run.')
    return max(candidates)[1]


def jsonl_segments(path):
    pattern = re.compile(re.escape(path.stem) + r'\.part(\d+)\.jsonl')
    parts = {0: path}
    for sibling in path.parent.iterdir():
        match = pattern.fullmatch(sibling.name)
        if match:
            parts[int(match[1])] = sibling
    return sorted(parts.items())


def read_jsonl(segments):
    for _, path in segments:
        with path.open(encoding='utf-8') as stream:
            for line_number, line in enumerate(stream, 1):
                try:
                    message = json.loads(line)
                    stamp = message['header']['stamp']
                    stamp_ns = int(stamp['sec']) * 10**9 + int(stamp['nanosec'])
                    for status in message['status']:
                        if status['name'] == STATUS:
                            values = {v['key']: v['value'] for v in status['values']}
                            if values.get('mode') == 'FAULT' and not values.get('controller_fault_reason'):
                                values['controller_fault_reason'] = status.get('message')
                            yield stamp_ns, status['hardware_id'], values
                except (ValueError, TypeError, KeyError) as error:
                    raise ValueError(f'{path}:{line_number}: {error}') from error


def read_bag(path):
    try:
        from diagnostic_msgs.msg import DiagnosticArray
        from rclpy.serialization import deserialize_message
        import rosbag2_py
    except ImportError as error:
        raise ValueError('Bag decoding requires a sourced ROS 2 environment with rosbag2_py.') from error
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    topics = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if topics.get(TOPIC) != 'diagnostic_msgs/msg/DiagnosticArray':
        raise ValueError(f'Bag lacks {TOPIC} of type diagnostic_msgs/msg/DiagnosticArray')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    while reader.has_next():
        _, payload, _ = reader.read_next()
        message = deserialize_message(payload, DiagnosticArray)
        stamp = message.header.stamp
        for status in message.status:
            if status.name == STATUS:
                values = {v.key: v.value for v in status.values}
                if values.get('mode') == 'FAULT' and not values.get('controller_fault_reason'):
                    values['controller_fault_reason'] = status.message
                yield stamp.sec * 10**9 + stamp.nanosec, status.hardware_id, values


def joint_vector(values, key):
    raw = values.get(key)
    if raw is None:
        return np.full(12, np.nan)
    vector = np.asarray(json.loads(raw), dtype=float)
    if vector.shape != (12,):
        raise ValueError(f'{key}: expected 12 joint entries')
    return vector


def joint_metrics(values):
    """Same diagnostic message and explicit feedback-valid bits for every comparison."""
    valid = joint_vector(values, 'joint_feedback_valid') >= .5
    ff = joint_vector(values, 'controller_request_effort_nm')
    layout = values.get('controller_request_interface_layout')
    if layout == 'effort_only':
        return {'abs_interface_effort_request_nm': np.where(valid, abs(ff), np.nan)}
    if layout != 'position,velocity,effort,kp,kd':
        return {}
    kp = joint_vector(values, 'controller_request_kp_nm_rad')
    kd = joint_vector(values, 'controller_request_kd_nm_s_rad')
    eq = joint_vector(values, 'controller_request_position_rad') - joint_vector(values, 'joint_position_rad')
    edq = joint_vector(values, 'controller_request_velocity_rad_s') - joint_vector(values, 'joint_velocity_rad_s')
    p = np.where(kp == 0, 0., kp * eq)
    d = np.where(kd == 0, 0., kd * edq)
    limits = joint_vector(values, 'joint_effort_limits_nm')
    # Cancellation is valid for the same-sample sum, but not for an L1 budget.
    # Neither proves which command reached the motor after transport and limiting.
    ratio = np.divide(abs(ff) + abs(p) + abs(d), limits, out=np.full(12, np.nan),
                      where=valid & np.isfinite(limits) & (limits > 0))
    return {'abs_position_error_rad': np.where(valid & (kp > 0), abs(eq), np.nan),
            'abs_velocity_error_rad_s': np.where(valid & (kd > 0), abs(edq), np.nan),
            'abs_same_sample_p_request_nm': np.where(valid, abs(p), np.nan),
            'abs_same_sample_d_request_nm': np.where(valid, abs(d), np.nan),
            'same_sample_l1_limit_ratio': ratio,
            'abs_same_sample_ff_plus_pd_request_nm': np.where(valid, abs(ff + p + d), np.nan)}


def body_velocity(values):
    """Rotate the world-frame estimate with the same R_zyx.T as /odom."""
    keys = ('base_vx_mps', 'base_vy_mps', 'base_vz_mps',
            'base_yaw_rad', 'base_pitch_rad', 'base_roll_rad')
    if any(values.get(k) in (None, 'null') for k in keys):
        return None
    x, y, z, yaw, pitch, roll = (float(values[k]) for k in keys)
    if not all(map(math.isfinite, (x, y, z, yaw, pitch, roll))):
        return None
    x, y = math.cos(yaw)*x + math.sin(yaw)*y, -math.sin(yaw)*x + math.cos(yaw)*y
    x, z = math.cos(pitch)*x - math.sin(pitch)*z, math.sin(pitch)*x + math.cos(pitch)*z
    return x, math.cos(roll)*y + math.sin(roll)*z


def summarize(records):
    by_mode = defaultdict(lambda: defaultdict(list))
    mode_counts = Counter()
    order_skipped = Counter()
    hardware_ids = set()
    first_fault = None
    for stamp, hardware, values in records:
        hardware_ids.add(hardware)
        if len(hardware_ids) > 1:
            raise ValueError('Multiple hardware IDs in one recording; analyze runs separately.')
        mode = values.get('mode', 'unknown')
        mode_counts[mode] += 1
        if mode == 'FAULT' and first_fault is None:
            first_fault = {'diagnostic_stamp_ns': stamp, 'reason': values.get('controller_fault_reason')}
            # Keep the first observed snapshot. Latched FAULT samples may
            # report unrelated, later transport events.
            keys = ('communication_ok', 'io_last_event', 'io_event_joint', 'io_motor_error',
                    'io_period_ms', 'io_timeout_count', 'imu_valid', 'imu_age_s', 'mpc_solver_healthy')
            first_fault['diagnostic_fields'] = {k: values[k] for k in keys if k in values}
        if mode not in ACTIVE:
            continue
        data = by_mode[mode]
        for key in ('requested_vx_mps', 'requested_vy_mps', 'requested_yaw_rad_s',
                    'submitted_vx_mps', 'submitted_vy_mps', 'submitted_yaw_rad_s',
                    'control_period_ms', 'mpc_policy_age_s', 'mpc_solve_ms', 'wbc_solve_ms',
                    'io_period_ms', 'imu_age_s'):
            data[key].append(float(values[key]) if values.get(key) not in (None, 'null') else math.nan)
        if values.get('estimate_valid') == 'true':
            for key in ('base_z_m', 'base_vx_mps', 'base_vy_mps', 'rear_knee_clearance_est_m'):
                if values.get(key) not in (None, 'null'):
                    data[key].append(float(values[key]))
            velocity = body_velocity(values)
            if velocity is not None:
                for axis, speed in zip(('x', 'y'), velocity):
                    data[f'estimated_body_v{axis}_mps'].append(speed)
                    target = data[f'submitted_v{axis}_mps'][-1]
                    if math.isfinite(target):
                        data[f'body_v{axis}_minus_submitted_mps'].append(speed - target)
        if values.get('joint_array_order') != ORDER:
            order_skipped[mode] += 1
            continue
        for key, array in joint_metrics(values).items():
            data[key].append(array)

    if not mode_counts:
        raise ValueError(f'No {STATUS} diagnostic samples found.')
    modes = {}
    for mode, data in by_mode.items():
        modes[mode] = {key: per_joint(items) if np.ndim(items) == 2 else stats(items)
                       for key, items in data.items()}
    return finite_json({
        'hardware_id': next(iter(hardware_ids)), 'mode_sample_counts': mode_counts,
        'first_recorded_fault': first_fault, 'by_active_mode': modes,
        'joint_records_skipped_unknown_order_by_mode': order_skipped,
        'friction_identification': {'identifiable_from_controller_diagnostics': False,
            'reason': 'Controller/SDK efforts lack independently calibrated joint output torque and separated gravity, inertia and external loads. No Fc/B estimates.'},
        'scope': 'Retained diagnostics only. L1 uses (|FF|+|P|+|D|)/limit at the host sample, before any hardware limiting. Torques are requests. Base velocity is world-frame. Body velocity and submitted commands are body-frame. Errors include transients. Diagnostics may miss peaks.'})


def analyze(path):
    path = Path(path)
    if path.is_dir() and (path / 'metadata.yaml').is_file():
        result = summarize(read_bag(path))
        result['source'] = {'bag': str(path), 'topic': TOPIC}
        return result
    if path.suffix != '.jsonl' or not path.is_file():
        raise ValueError('Expected a diagnostic .jsonl file or a bag directory containing metadata.yaml.')
    segments = jsonl_segments(path)
    result = summarize(read_jsonl(segments))
    result['source'] = {'jsonl': [str(p) for _, p in segments],
                        'missing_rotated_parts': segments[-1][0] + 1 - len(segments)}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path, nargs='?',
                        help='bag directory or initial diagnostic JSONL (default: newest in project recording locations)')
    parser.add_argument('--output', type=Path, help='write a JSON report (default: stdout)')
    args = parser.parse_args()
    if args.output and args.output.suffix != '.json':
        parser.error('--output must be a .json file')
    try:
        recording = args.recording if args.recording is not None else latest_recording()
        report = json.dumps(analyze(recording), ensure_ascii=False, indent=2, allow_nan=False)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(report + '\n', encoding='utf-8')
        else:
            print(report)
    except (ValueError, RuntimeError, OSError) as error:
        parser.exit(2, f'{error}\n')


if __name__ == '__main__':
    main()
