#!/usr/bin/env python3
"""Compare matched Fortress Joy trials. Report failures, never pool different inputs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re

import numpy as np
from analyze_cycle_trace import parse_file


def percentile(x, p=99):
    return round(float(np.percentile(np.abs(x), p)), 5) if x.size else None


def footprint_metrics(data, control, physics, joints, stance):
    """Horizontal FK relative to the yaw-aligned base, in simulated millimetres."""
    import xml.etree.ElementTree as ET
    from scipy.spatial.transform import Rotation
    import yaml

    config = yaml.safe_load((data.parent / 'controllers.yaml').read_text())
    params = config['nmpc_wbc_controller']['ros__parameters']
    nominal = np.asarray(params['nominal_joint_positions'])
    # Append the configured level stance as a single additional FK sample.
    q = np.vstack((joints, nominal))
    model = ET.parse(Path(__file__).resolve().parents[1] /
                     'src/custom_dog_description/urdf/custom_dog.urdf')
    time = control['time_s']
    quat = np.column_stack([np.interp(time, physics['time_s'], physics['q'+axis]) for axis in 'xyzw'])
    base = Rotation.from_quat(np.vstack((quat, [0., 0., 0., 1.])))
    level = Rotation.from_euler('z', -base.as_euler('ZYX')[:, 0]) * base
    errors = []
    for i, leg in enumerate(('FR', 'FL', 'RR', 'RL')):
        rotation = level
        position = np.zeros((len(q), 3))
        for j, name in enumerate(('hip', 'thigh', 'calf', 'foot')):
            joint = model.find(f"joint[@name='{leg}_{name}_joint']")
            origin = joint.find('origin')
            position += rotation.apply(np.fromstring(origin.get('xyz'), sep=' '))
            rotation = rotation * Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' '))
            if j < 3:
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                rotation = rotation * Rotation.from_rotvec(q[:, 3*i+j, None] * axis)
        errors.append(1000 * (position[:-1, :2] - position[-1, :2]))
    errors = np.stack(errors, axis=1)
    # A moving foot needs lead at touchdown. Compare diagonal midpoints
    # instead, discarding partial intervals, dropouts and parking transfers.
    diagonal_s = .5 * params['trot_period_s'] - params['trot_double_support_s']
    mode = control['policy_mode']
    samples = []
    for group in np.split(np.arange(len(time)), 1 + np.flatnonzero(np.diff(mode))):
        legs = {9: [0, 3], 6: [1, 2]}.get(mode[group[0]])
        if (not legs or group[0] == 0 or group[-1]+1 == len(time)
                or abs(time[group[-1]+1] - time[group[0]] - diagonal_s) > .015
                or np.any(np.diff(time[group]) > .008) or np.any(control['transfer_active'][group])):
            continue
        center = len(group) // 2
        samples.extend(errors[group[center-2:center+3]][:, legs].mean(axis=0))
    final = time >= time[-1] - .30

    def rms(values):
        return round(float(np.sqrt(np.mean(np.sum(np.square(values), axis=1)))), 2)

    result = {'mid_support_feet': len(samples),
              'mid_support_rms_mm': rms(samples) if samples else None}
    if samples:
        result['mid_lateral_rms_mm'] = rms(np.asarray(samples)[:, 1:2])
        result['mid_lateral_abs_p95_mm'] = percentile(np.asarray(samples)[:, 1], 95)
    if stance[final].all() and np.count_nonzero(final) >= 65:
        parked = np.median(errors[final], axis=0)
        result.update(parked_rms_mm=rms(parked), parked_lateral_rms_mm=rms(parked[:, 1:2]),
                      parked_xy_mm=parked.round(2).tolist())
    return result


def summarize(case, meta, footprint=False):
    data = case / 'replay' if (case / 'replay/result.json').exists() else case
    c = np.atleast_1d(np.genfromtxt(data / 'controller.csv', delimiter=',', names=True))
    t = np.atleast_1d(np.genfromtxt(data / 'physics.csv', delimiter=',', names=True))
    dt = np.diff(c['time_s'])
    if (not len(dt) or not len(t) or not np.all(dt > 0) or not np.all(np.diff(t['time_s']) > 0)
            or not all(np.isfinite(t[key]).all() for key in ('z', 'roll', 'pitch'))):
        raise ValueError('missing or nonmonotonic simulation telemetry')
    adjacent = (dt >= .003) & (dt < .005)
    trot = c['mode'] == 4
    if not trot.any() and not meta.get('quiet_only'):
        raise ValueError('missing Trot telemetry')
    stance = (c['mode'] == 3) & (c['wbc_support'] == 15) & (c['transfer_active'] == 0)
    active = trot if trot.any() else stance
    switch = (adjacent & trot[1:] & trot[:-1] & np.isin(c['policy_mode'][:-1], [6, 9])
              & (c['policy_mode'][1:] == 15))

    def group(key, n=12):
        return np.column_stack([c[f'{key}_{i}'] for i in range(n)])

    def step(x, mask):
        return percentile(np.diff(x, axis=0)[adjacent & mask[1:] & mask[:-1]])

    ff = group('wbc_ff')
    # This reconstructs a controller-side request before packet delay and limiting.
    request = ff + group('kp')*(group('q_cmd')-group('q')) + group('kd')*(group('dq_cmd')-group('dq'))
    delta = np.diff(group('qp_fz', 4).sum(axis=1))[switch]
    begin, end = c['time_s'][active][[0, -1]]
    window = (t['time_s'] >= begin) & (t['time_s'] <= end+.3)
    if not window.any():
        raise ValueError('ground truth does not cover control interval')
    if (not np.isfinite(request[active]).all() or not np.isfinite(delta).all()
            or not (c['valid'][active] == 1).all()):
        raise ValueError('invalid controller telemetry')
    result = dict(
        transitions=int(switch.sum()), qp_drop_gt_50N=int((delta < -50.).sum()),
        qp_step_median_N=round(float(np.median(delta)), 4) if len(delta) else None,
        ff_step_p99_Nm=step(ff, active), request_step_p99_Nm=step(request, active),
        stance_request_step_p99_Nm=step(request, stance), request_peak_Nm=percentile(request[active], 100),
        simulated_effort_step_p99_Nm=step(group('simulated_effort'), active),
        truth_min_cm=round(100*float(t['z'][window].min()), 4),
        roll_peak_deg=percentile(np.rad2deg(t['roll'][window]), 100),
        pitch_peak_deg=percentile(np.rad2deg(t['pitch'][window]), 100),
        missing_or_irregular_intervals=int((~adjacent).sum()),
        replay_lateness_ms=round(meta['max_replay_lateness_sim_s']*1000, 4))
    if footprint:
        result['footprint'] = footprint_metrics(data, c, t, group('q'), stance)
        diagonal = np.isin(c['policy_mode'], [6, 9])
        change = adjacent & diagonal[:-1] & diagonal[1:] & (np.diff(c['policy_mode']) != 0)
        result['diagonal_q_step_max_rad'] = percentile(np.diff(group('q_cmd'), axis=0)[change], 100)
        if 'policy_q_model_0' in c.dtype.names and change.any():
            # Compare the last swing command with the corresponding raw policy,
            # before the 40 ms handoff. The canonical model orders FL, FR, RL, RR.
            q_policy = group('policy_q_model').reshape(-1, 4, 3)[:, [1, 0, 3, 2]]
            error = group('q_cmd').reshape(-1, 4, 3) - q_policy
            residual = np.vstack([error[i, [1, 2] if c['policy_mode'][i] == 9 else [0, 3]]
                                  for i in np.flatnonzero(change)])
            result['incoming_policy_command_rms_rad'] = round(float(np.sqrt(np.mean(residual**2))), 6)
            result['incoming_policy_hip_abs_p95_rad'] = percentile(residual[:, 0], 95)
    return result


def capture_status(case, result):
    fingerprint = next((case/name for name in ('inputs.sha256', 'controller-library.sha256')
                        if (case/name).is_file()), None)
    if fingerprint:
        result['controller_sha256'] = fingerprint.read_text().split()[0]
    if (case/'profile').is_file():
        result['launch_options'] = (case/'profile').read_text().splitlines()
    segments = sorted((case/'trace').glob('wbc_replay.*.bin'))
    if segments:
        a = np.concatenate([parse_file(f)[0] for f in segments])
        result['solver_rejections'] = int(((a['flags'] & 8) == 0).sum())
        if 'allocation_us' in a.dtype.names:
            overlap = (a['flags'] & 32) != 0
            result.update(transfer_p99_us=percentile(a['allocation_us'][overlap]),
                          missing_peak_N=percentile(a['missing_n'][overlap], 100))
    log = case / 'launch.log'
    if log.exists():
        messages = log.read_text(errors='replace').splitlines()
        last = [s for s in messages if 'Motor physics cumulative stats:' in s]
        if 'failed' in result:
            result['fault_evidence'] = [s for s in messages if any(x in s for x in (
                'entering FAULT', ' -> FAULT', 'QP is infeasible', 'could not be solved',
                'Invalid delay-aware', 'safety violation'))][-8:]
        if last:
            result['last_motor_counters'] = {k: float(v) for k, v in re.findall(
                r'(sim_time|over_nominal|over_guard|peak_ratio|envelope_violations|stale_window_samples)=([\d.]+)', last[-1])}
    return result


def compare(cases, footprint=False):
    capture = None
    delivered = None
    results = {}
    for case in cases:
        path = case / 'replay/result.json'
        if not path.exists():
            path = case / 'result.json'
        meta = json.loads(path.read_text())
        key = (meta['capture']['sha256'], meta['selected_input_frames'], meta['last_source_frame_ns'],
               meta.get('quiet_only'), meta['capture'].get('standing_trot_enable'))
        if capture is None:
            capture = key
        if capture != key:
            raise ValueError(f'{case}: Joy input or enable sequence differs')
        if meta['passed']:
            with (path.parent/'published-joy.csv').open() as stream:
                rows = list(csv.DictReader(stream))
            if len(rows) != meta['selected_input_frames']:
                raise ValueError(f'{case}: incomplete published commands')
            actual = [(int(row['source_ns']), *(float(row[k]) for k in
                       ('vx_mps','vy_mps','yaw_rad_s'))) for row in rows]
            digest = hashlib.sha256(json.dumps(actual, allow_nan=False).encode()).hexdigest()
            if delivered is not None and digest != delivered:
                raise ValueError(f'{case}: different delivered velocity sequence')
            delivered = digest
            results[str(case)] = summarize(case, meta, footprint)
        else:
            results[str(case)] = {'failed': meta.get('error', 'did not complete')}
        capture_status(case, results[str(case)])
    return {'input_sha256': capture[0], 'commands_sha256': delivered, 'trials': results}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', type=Path)
    parser.add_argument('--footprint', action='store_true',
                        help='Compare diagonal midpoint and parked FK to each trial’s nominal stance')
    args = parser.parse_args()
    report = compare(args.cases, args.footprint)
    print(json.dumps(report, indent=2, allow_nan=False))
    raise SystemExit(int(any('failed' in row for row in report['trials'].values())))
