#!/usr/bin/env python3
"""Compare WBC acceleration formulations on recorded diagonal and overlap inputs."""
import argparse
import csv
import io
from pathlib import Path
import subprocess
import sys

import numpy as np

from analyze_cycle_trace import LEGACY_WBC_REPLAY_DTYPE, WBC_REPLAY_DTYPE, parse_file


def replay_records(paths):
    previous = None
    for path in paths:
        rows, quality = parse_file(path)
        if quality['header']['type_id'] != 3:
            raise ValueError(f'{path}: expected a WBC replay segment')
        if rows.dtype != WBC_REPLAY_DTYPE:
            infer_history = rows.dtype == LEGACY_WBC_REPLAY_DTYPE
            promoted = np.zeros(len(rows), dtype=WBC_REPLAY_DTYPE)
            for field in rows.dtype.names:
                promoted[field] = rows[field]
            if 'normal_force_weight' not in rows.dtype.names:
                promoted['normal_force_weight'] = -1.  # Older solvers used the task file.
            if 'contact_motion_weights' not in rows.dtype.names:
                if not np.isin(rows['mode'], [6, 9]).all():
                    raise ValueError(f'{path}: gait overlap weights missing')
                promoted['contact_motion_weights'] = 1.
            for row in promoted:
                if (infer_history and previous is not None and int(previous['sequence']) + 1 == int(row['sequence'])
                        and previous['mode'] == row['mode'] and int(previous['flags']) & 8
                        and int(row['flags']) & 1):
                    supports = [(int(row['mode']) & (8 >> i)) != 0 for i in range(4)]
                    if (np.isposinf(previous['normal_bounds'][supports]).all()
                            and np.isposinf(row['normal_bounds'][supports]).all()):
                        row['previous_ff'] = previous['solution'][30:]
                        row['flags'] = int(row['flags']) | 16
                previous = row
            rows = promoted
        if len(rows):
            previous = rows[-1]
            yield rows


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__, epilog=
        'Enable capture with CUSTOM_DOG_WBC_REPLAY=1 and CUSTOM_DOG_CYCLE_TRACE_DIR set to an existing directory. '
        'Build the offline tool with cmake --build build/custom_dog_control --target replay_wbc.')
    parser.add_argument('segments', nargs='+', type=Path, help='wbc_replay.NNNNN.bin in capture order')
    parser.add_argument('--solver', type=Path, default=root/'build/custom_dog_control/replay_wbc')
    parser.add_argument('--urdf', type=Path, default=root/'src/custom_dog_description/urdf/custom_dog.urdf')
    parser.add_argument('--task', type=Path, default=root/'src/custom_dog_control/config/nmpc/task.info')
    parser.add_argument('--weight', type=float, help='override support FF continuity weight in both alternatives')
    parser.add_argument('--normal-weight', type=float, help='override the support-foot normal force weight (-1 inherits task file)')
    parser.add_argument('--start', type=int, help='first included solver sequence')
    parser.add_argument('--end', type=int, help='last included solver sequence')
    parser.add_argument('--redistribute', action='store_true',
                        help='reconstruct overlap force from unmodified feasible input and recorded history')
    args = parser.parse_args()
    solver_args = [args.solver, args.urdf, args.task]
    if args.redistribute:
        solver_args.append('--redistribute')
    if args.normal_weight is not None:
        if not np.isfinite(args.normal_weight) or (args.normal_weight < 0. and args.normal_weight != -1.):
            parser.error('--normal-weight must be -1 or finite and nonnegative')
        solver_args += ['--normal-weight', str(args.normal_weight)]
    if args.weight is not None:
        if not 0. <= args.weight <= 10.:
            parser.error('--weight must be in [0, 10]')
        solver_args += ['--weight', str(args.weight)]
    blocks = []
    for rows in replay_records(args.segments):
        if args.redistribute and (rows['weight_n'] <= 0).any():
            parser.error('redistribution requires the full 2496-byte WBC snapshots')
        if args.start is not None:
            rows = rows[rows['sequence'] >= args.start]
        if args.end is not None:
            rows = rows[rows['sequence'] <= args.end]
        blocks.append(rows)
    if not blocks or not any(len(b) for b in blocks):
        parser.error('no matching solver inputs')
    snapshots = np.concatenate(blocks)
    if (snapshots['sequence'][1:] <= snapshots['sequence'][:-1]).any():
        parser.error('duplicate or unordered sequences; supply segments from a single capture')
    result = subprocess.run(solver_args, input=snapshots.tobytes(), stdout=subprocess.PIPE, check=True)
    if not args.redistribute and args.weight is None and args.normal_weight is None:
        # Verify matching branch reproduces the captured model, task file,
        # solver history, and all actuator decisions. Reject a stale model.
        outputs = list(csv.DictReader(io.StringIO(result.stdout.decode())))
        if len(outputs) != 2 * len(snapshots):
            raise ValueError('missing solver alternatives')
        for i, row in enumerate(snapshots):
            if int(row['flags']) & 8:
                matched = outputs[2*i + bool(int(row['flags']) & 4)]
                error = float(matched['recorded_ff_delta'])
                if not np.isfinite(error) or error > 1e-3:
                    raise ValueError(f"solver sequence {int(row['sequence'])}: recorded FF mismatch {error:.6g} Nm")
    sys.stdout.buffer.write(result.stdout)


if __name__ == '__main__':
    main()
