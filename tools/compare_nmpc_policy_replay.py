#!/usr/bin/env python3
"""Compare policy_replay.csv outputs from the probe_control_timing replay."""

import argparse
import csv
import json
import math
from pathlib import Path

from analyze_timing_probe import stats


EXACT_FIELDS = {"solve", "model_time_s", "policy_mode", "next_contact_mode", "nominal_forces_valid"}
TROT_MODES = {"6", "9"}


def read_replay(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def timings(rows):
    return {
        "all": stats([float(row["solve_ms"]) for row in rows]),
        "both_trot_diagonals": stats([float(row["solve_ms"]) for row in rows if row["policy_mode"] in TROT_MODES]),
    }


def compare(baseline, candidate, atol, rtol):
    numeric_fields = [field for field in baseline[0] if field != "solve_ms" and field not in EXACT_FIELDS]
    differences = {}
    exact_errors = []
    value_errors = []
    for a, b in zip(baseline, candidate):
        for field in sorted(EXACT_FIELDS):
            if a[field] != b[field]:
                exact_errors.append((a["solve"], field, a[field], b[field]))
        for field in numeric_fields:
            x, y = float(a[field]), float(b[field])
            if not math.isclose(x, y, rel_tol=rtol, abs_tol=atol):
                value_errors.append((a["solve"], field, a[field], b[field]))
            delta = 0.0 if x == y else abs(y - x)
            if not math.isfinite(delta):
                delta = math.inf
            group = field if field == "time_to_contact_change_s" else field.rsplit("_", 1)[0]
            differences[group] = max(differences.get(group, 0.0), delta)
    return {
        "same_model_time_and_modes": not exact_errors,
        "policy_within_tolerance": not value_errors,
        "atol": atol,
        "rtol": rtol,
        "replayed_solves": len(baseline),
        "max_absolute_policy_difference": {
            key: value if math.isfinite(value) else None for key, value in differences.items()
        },
        "exact_error_count": len(exact_errors),
        "numeric_error_count": len(value_errors),
        "first_errors": (exact_errors + value_errors)[:10],
        "baseline_solve_ms": timings(baseline),
        "candidate_solve_ms": timings(candidate),
    }


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="Example: compare_nmpc_policy_replay.py baseline/policy_replay.csv candidate/policy_replay.csv",
    )
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--rtol", type=float, default=1e-8)
    parser.add_argument("--atol", type=float, default=1e-8)
    args = parser.parse_args()
    if any(not math.isfinite(value) or value < 0 for value in (args.rtol, args.atol)):
        parser.error("tolerances must be finite and nonnegative")
    baseline = read_replay(args.baseline)
    candidate = read_replay(args.candidate)
    if (not baseline or len(baseline) != len(candidate) or baseline[0].keys() != candidate[0].keys()
            or not baseline[0].keys() >= EXACT_FIELDS | {"solve_ms"}):
        parser.error("expected matching replay schemas and nonempty sample counts")
    result = compare(baseline, candidate, args.atol, args.rtol)
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(not (result["same_model_time_and_modes"] and result["policy_within_tolerance"]))


if __name__ == "__main__":
    raise SystemExit(main())
