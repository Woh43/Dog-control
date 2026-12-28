"""Rescore retained trials, including failed ones. Never change raw trial artifacts."""

import argparse
import csv
import json
from pathlib import Path

from score import score

FIELDS = [
    "engine",
    "scenario",
    "seed",
    "passed",
    "error",
    "cost",
    "score_version",
    "start_sim_s",
    "first_step_s",
    "segments",
    "mirror",
    "reverse_stop_m",
    "wbc_transitions",
    "reference",
    "qp_load_rms",
    "qp_rear_share_p05",
    "physics_motion_peak",
    "peak_joint",
    "peak_elapsed_s",
    "tracking_rmse",
    "z_min",
    "z_std",
    "tilt_rms_deg",
    "rear_knee_min_m",
    "foot_rmse_m",
    "approach_p95_mps",
    "peak_ratio",
    "sampled_motion_peak",
    "slew_p99_nm_s",
    "power_abs_w",
    "stop_m",
    "stop_z_min",
    "wall_s",
    "model_load_s",
    "stats_end_s",
    "physics_s",
    "controller_s",
    "policy_hz",
    "mpc_p95_ms",
    "wbc_p95_ms",
    "parameters",
]


def compare_engines(rows):
    """Signed MuJoCo minus Gazebo gaps within each validation case."""
    pairs = {}
    for row in rows:
        name = Path(row["directory"]).name
        if not name.startswith("validation-"):
            continue
        label = name.split("-")[1]
        key = (label, row["scenario"], row["seed"])
        engines = pairs.setdefault(key, {})
        if row["engine"] in engines:
            raise ValueError("duplicate validation case")
        engines[row["engine"]] = row
    deltas = []
    for (label, scenario, seed), engines in pairs.items():
        gz, mj = engines["gazebo"], engines["mujoco"]
        if gz["parameters"] != mj["parameters"] or gz["imu"] != mj["imu"]:
            raise ValueError("unpaired validation inputs")
        result = {
            "candidate_index": int(label),
            "scenario": scenario,
            "seed": seed,
            "passed": gz["passed"] and mj["passed"],
        }
        deltas.append(result)
        if not result["passed"]:
            result["errors"] = {k: r.get("error") for k, r in engines.items()}
            continue
        for key in (
            "start_sim_s",
            "first_step_s",
            "reverse_stop_m",
            "sampled_motion_peak",
            "physics_motion_peak",
            "z_min",
            "rear_knee_min_m",
            "qp_rear_share_p05",
            "tracking_rmse",
        ):
            if gz.get(key) is not None and mj.get(key) is not None:
                result[key] = mj[key] - gz[key]
        if scenario in ("short", "side", "side_right", "mixed"):
            result["velocity_gaps"] = [
                [a - b for a, b in zip(m["actual"], g["actual"])]
                for m, g in zip(mj["segments"], gz["segments"])
            ]
        if gz.get("mirror") and mj.get("mirror"):
            result["symmetry_gap_mps"] = mj["mirror"]["speed_gap_mps"] - gz["mirror"]["speed_gap_mps"]
    return deltas


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("runs", nargs="+", type=Path)
    args = cli.parse_args()
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, ["run", *FIELDS])
        writer.writeheader()
        for run in args.runs:
            for old in json.loads((run / "summary.json").read_text()):
                trial = run / Path(old["directory"]).name
                row = {
                    k: old.get(k) for k in ("engine", "scenario", "imu", "seed", "parameters", "wall_s")
                }
                row.update(score(trial))
                values = {k: row.get(k) for k in FIELDS}
                for k, v in values.items():
                    if isinstance(v, (list, dict)):
                        values[k] = json.dumps(v)
                writer.writerow(dict(run=str(trial), **values))


if __name__ == "__main__":
    main()
