#!/usr/bin/env python3
"""Offline diagnostics and sealed inputs. Never publish recorded ROS messages."""

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

from trial import ROOT, dump

sys.path.insert(0, str(ROOT / "tools"))
import analyze_control_recording as control
import analyze_joint_tracking as tracking
from export_fortress_joy import export


def analyze(bag, out):
    report = control.analyze(bag)
    dump(out / "control.json", report)
    info = {
        "source": bag.name,
        "modes": report["mode_sample_counts"],
        "fault": report["first_recorded_fault"],
    }
    if info["modes"].get("MPC_TROT", 0):
        result = tracking.analyze(control.read_bag(bag), tracking.read_states(bag))
        dump(out / "tracking.json", result)
        info["tracking"] = result["status"]
    return info


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out", type=Path)
    cli.add_argument(
        "--bag", type=Path, help="Unpacked bag directory. Default: verified 2026-12-25 suite."
    )
    cli.add_argument("--joy", nargs=3, metavar=("DB_FILE", "START_NS", "END_NS"))
    args = cli.parse_args()
    out = args.out.resolve()
    if args.bag and out.is_relative_to(args.bag.resolve()):
        cli.error("choose a fresh directory outside the bag")
    if args.joy and not args.bag:
        cli.error("--joy requires --bag")
    out.mkdir(parents=True)
    with tempfile.TemporaryDirectory() as tmp:
        if args.bag:
            bags = [args.bag.resolve(strict=True)]
            window = args.joy
        else:
            archive = ROOT / "datasets/rosbag/2026-12-25"
            subprocess.run(["sha256sum", "-c", "SHA256SUMS"], cwd=archive, check=True)
            bags = []
            for suffix in ("01", "31", "47"):
                name = "dog_20261225_1134" + suffix
                subprocess.run(
                    ["tar", "--zstd", "-xf", archive / (name + ".tar.zst"), "-C", tmp, name], check=True
                )
                bags.append(Path(tmp) / name)
            window = ("bag_0.db3", 1798169706200000000, 1798169731470000000)
            subprocess.run(
                [
                    sys.executable,
                    ROOT / "tools/export_sim_measurements.py",
                    "--imu-only",
                    bags[0] / "bag_0.db3",
                    out / "imu.npz",
                    "--imu-ns",
                    "1798169655677241130",
                    "1798169659677050522",
                ],
                check=True,
            )
        rows = []
        for bag in bags:
            dest = out / bag.name
            dest.mkdir()
            rows.append(analyze(bag, dest))
        if window:
            db, start, end = window
            source = (bags[-1] / db).resolve(strict=True)
            if source.parent != bags[-1] or source.suffix != ".db3":
                cli.error("expected a SQLite segment in the selected bag")
            rows[-1]["joy"] = export(source, int(start), int(end), out / "input", False)
        dump(out / "summary.json", rows)


if __name__ == "__main__":
    main()
