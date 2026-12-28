#!/usr/bin/env python3
"""Bounded simulation search. Results stay in an exclusive experiment directory."""

import argparse
import json
import math
import multiprocessing
import os
import subprocess
import time
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait
from pathlib import Path

from parameters import LAYERS
from report import compare_engines
from trial import ROOT, dump, evaluate


def aggregate(rows):
    if not rows or not all(r["passed"] for r in rows):
        return None
    costs = sorted(r["cost"] for r in rows)
    tail = costs[-math.ceil(0.1 * len(costs)) :]
    return 0.7 * sum(costs) / len(costs) + 0.3 * sum(tail) / len(tail)


def dispatch(pool, jobs, domain, workers, imu):
    # Keep a domain leased until BOTH child processes have shut down.
    # Long jobs first. Yield the original index so a fast job can never
    # accidentally change the CMA-ES candidate/scenario pairing.
    pending = iter(
        sorted(enumerate(jobs), key=lambda pair: (pair[1][1] != "gazebo", pair[1][2] == "short"))
    )
    active = {}

    def submit(slot):
        item = next(pending, None)
        if item is not None:
            index, job = item
            f = pool.submit(evaluate, *job, slot, imu)
            active[f] = (index, slot)

    for slot in range(domain, domain + workers):
        submit(slot)
    while active:
        done, _ = wait(active, return_when=FIRST_COMPLETED)
        for future in done:
            index, slot = active.pop(future)
            result = future.result()
            submit(slot)
            yield index, result


def run(args, pool):
    rows = []

    def batch(label, candidates, engines, scenarios, seeds):
        jobs = [
            (args.out / f"{label}-{i}-{engine}-{j}-{seed}", engine, name, seed, values)
            for i, values in enumerate(candidates)
            for engine in engines
            for j, name in enumerate(scenarios)
            for seed in seeds
        ]
        stride = len(engines) * len(scenarios) * len(seeds)
        group = [None] * len(jobs)
        start = time.monotonic()
        for index, row in dispatch(pool, jobs, args.domain, args.workers, args.imu):
            group[index] = row
            dump(args.out / "summary.json", rows + [r for r in group if r is not None])
        rows.extend(group)
        dump(
            args.out / f"{label}-timing.json",
            {
                "wall_s": time.monotonic() - start,
                "sum_trial_s": sum(row["wall_s"] for row in group),
                "jobs": len(group),
            },
        )
        return [aggregate(group[i : i + stride]) for i in range(0, len(jobs), stride)]

    best = json.loads(args.start.read_text()) if args.start else {}
    if args.layers:
        import cma
        import numpy as np

        training = ([args.engine], args.scenarios, args.seeds)
        (best_cost,) = batch("initial", [best], *training)
        if best_cost is None:
            raise RuntimeError("training baseline failed, inspect summary.json before searching")
        challenger_cost = math.inf
        for layer in args.layers:
            bounds = LAYERS[layer]
            low, high = np.log([[lo, hi] for _, lo, hi in bounds.values()]).T
            initial = np.log([best.get(k, b[0]) for k, b in bounds.items()])
            es = cma.CMAEvolutionStrategy(
                (initial - low) / (high - low),
                0.19,
                {
                    "bounds": [0, 1],
                    "popsize": args.population,
                    "seed": args.rng,
                    "verbose": -9,
                    "verb_log": 0,
                },
            )
            for g in range(args.generations):
                population = es.ask()
                candidates = [
                    dict(best, **dict(zip(bounds, np.exp(low + x * (high - low)).tolist())))
                    for x in population
                ]
                costs = batch(f"{layer}-{g}", candidates, *training)
                if all(x is None for x in costs):
                    raise RuntimeError("entire generation failed; inspect telemetry")
                es.tell(population, [x if x is not None else 1e6 for x in costs])
                for candidate, cost in zip(candidates, costs):
                    if cost is not None and cost < challenger_cost:
                        challenger_cost = cost
                        dump(args.out / "challenger.json", candidate)
                    if cost is not None and cost < best_cost:
                        best, best_cost = candidate, cost
                dump(args.out / "candidate.json", best)
                print(layer, g, "best training score", best_cost, flush=True)
    if args.validate or not args.layers:
        # Pair the original controller and candidate on identical held-out cases.
        costs = batch(
            "validation",
            [{}, best] if best else [{}],
            ["gazebo", "mujoco"] if args.cross else [args.engine],
            args.validate or args.scenarios,
            args.holdout if args.validate else args.seeds,
        )
        dump(args.out / "validation.json", {"costs": costs, "candidate": best})
        if args.cross:
            dump(args.out / "mujoco-minus-gazebo.json", compare_engines(rows))
        if None in costs:
            raise SystemExit("validation failed; inspect summary.json, no parameters applied")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out", type=Path)
    cli.add_argument("--engine", choices=["gazebo", "mujoco"], default="gazebo")
    cli.add_argument("--domain", type=int, default=100)
    cli.add_argument("--workers", type=int, choices=range(1, 5), default=1)
    cli.add_argument("--scenarios", nargs="+", default=["short"])
    cli.add_argument("--seeds", nargs="+", type=int, default=[0])
    cli.add_argument("--layers", choices=LAYERS, nargs="+")
    cli.add_argument("--imu", type=Path, help="paired stationary IMU residuals from bags.py")
    cli.add_argument("--start", type=Path)
    cli.add_argument("--generations", type=int, default=1)
    cli.add_argument("--population", type=int, default=4)
    cli.add_argument("--rng", type=int, default=93)
    cli.add_argument("--validate", nargs="+")
    cli.add_argument("--holdout", nargs="+", type=int, default=[0, 17])
    cli.add_argument("--cross", action="store_true")
    cli.add_argument("--trace-wbc", action="store_true", help="save per-trial WBC replay inputs")
    cli.add_argument(
        "--match-clock",
        action="store_true",
        help="pace MuJoCo at the same 0.5 wall-time factor as flat Fortress",
    )
    args = cli.parse_args()
    if (
        not 80 <= args.domain <= 121 - args.workers
        or args.population < 4
        or args.generations < 1
        or args.rng < 1
    ):
        cli.error("invalid domains, population, generation count or random seed")
    if args.trace_wbc and (
        "handoff" in (args.layers or [])
        or (args.start and any(json.loads(args.start.read_text()).get(k) for k in LAYERS["handoff"]))
    ):
        cli.error("WBC replay v3 cannot represent handoff objectives")
    if args.layers and (len(set(args.layers)) != len(args.layers) or args.cross and not args.validate):
        cli.error("each layer once; use --validate for cross-validation")
    if any(len(set(group)) != len(group) or min(group) < 0 for group in [args.holdout, args.seeds]):
        cli.error("unique nonnegative perturbation seeds required")
    for group in (args.scenarios, args.validate or []):
        if len(group) != len(set(group)):
            cli.error("each scenario once per batch")
    if args.imu and not args.imu.is_file():
        cli.error("missing IMU residuals")
    # Do not oversubscribe restricted CPU sets with multiple SQP thread pools.
    args.workers = min(args.workers, max(1, len(os.sched_getaffinity(0)) // 4))
    args.out.mkdir(parents=True)
    dump(
        args.out / "experiment.json",
        {
            "args": {k: str(v) for k, v in vars(args).items()},
            "commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        },
    )
    os.environ["CUSTOM_DOG_TUNING_TRACE_WBC"] = "1" if args.trace_wbc else "0"
    os.environ["CUSTOM_DOG_MATCH_FORTRESS_CLOCK"] = "1" if args.match_clock else "0"
    with ProcessPoolExecutor(args.workers, mp_context=multiprocessing.get_context("spawn")) as pool:
        run(args, pool)


if __name__ == "__main__":
    main()
