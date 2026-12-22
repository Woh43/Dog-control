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


def summarize(case, meta):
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


def compare(cases):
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
            results[str(case)] = summarize(case, meta)
        else:
            results[str(case)] = {'failed': meta.get('error', 'did not complete')}
        capture_status(case, results[str(case)])
    return {'input_sha256': capture[0], 'commands_sha256': delivered, 'trials': results}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', type=Path)
    report = compare(parser.parse_args().cases)
    print(json.dumps(report, indent=2, allow_nan=False))
    raise SystemExit(int(any('failed' in row for row in report['trials'].values())))
