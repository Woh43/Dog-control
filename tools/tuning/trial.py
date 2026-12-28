"""Simulation-only baseline, input, actuator and trial orchestration."""

import fcntl
import hashlib
import json
import math
import os
import random
import runpy
import signal
import subprocess
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
DOG = ROOT / "src/custom_dog_control"
DESC = ROOT / "src/custom_dog_description/urdf"
NODE = "nmpc_wbc_controller"


def baseline():
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(
        control_frequency_hz="", task_file="", trot_stop_recovery="true"
    )
    merge = runpy.run_path(str(DOG / "launch/real.launch.py"))["merged_controller_config"]
    config, _ = merge(
        context,
        DOG / "config/controllers.yaml",
        DOG / "config/real_controller.yaml",
        str(DESC / "custom_dog.urdf"),
    )
    manager = config["controller_manager"]["ros__parameters"]
    p = config[NODE]["ros__parameters"]
    if (
        manager["update_rate"],
        p["mpc_frequency_hz"],
        p["trot_period_s"],
        p["raibert_foot_placement"],
        p["smooth_swing_xy"],
        p["legacy_joy_layout"],
        p["stop_contact_transfer"],
        p["motor_pd_budget_horizon_s"],
    ) != (250, 50, 0.6, True, True, True, True, 0):
        raise ValueError("expected 93c59ae Run Dog timing, Raibert and motor model")
    manager["use_sim_time"] = True
    p.update(
        hardware_mode="fortress_hybrid",
        use_sim_time=True,
        simulation_passive_hold=True,
        simulation_control_trace=True,
        # Simulated effort has known units, unlike the uncalibrated SDK field.
        fault_on_effort_limit=True,
        use_sim_ground_truth=False,
    )
    return config


def motors(seed):
    # Hypotheses, not fitted motor constants. Common random numbers per candidate.
    rng = random.Random(seed)

    def scale(value):
        return value * rng.uniform(0.75, 1.25) if seed else value

    return {
        "delay_ms": rng.choice([3, 4, 6, 7]) if seed else 5,
        "coulomb": [x for _ in range(4) for x in (0.0, 0.0, scale(0.45))],
        "viscous": [x for _ in range(4) for x in (0.0, 0.0, scale(0.0175))],
    }


def scenario(path, name):
    if name == "short":
        # Reverse, stop, restart forward, final neutral.
        legs = [(1.8, -0.3, 0, 0), (2.4, 0, 0, 0), (1.8, 0.3, 0, 0)]
    elif name in ("side", "side_right"):
        legs = [(2.4, 0, 0.3, 0), (2.4, 0, 0, 0), (2.4, 0, -0.3, 0)]
        if name == "side_right":
            legs.reverse()
    elif name == "mixed":
        legs = [(2.4, 0.45, 0.2, 0.45), (2.4, 0, 0, 0), (2.4, -0.35, -0.2, -0.45)]
    else:
        return Path(name).resolve(strict=True)
    samples = []

    def axis(v):
        return -math.copysign(0.08 + 0.92 * abs(v), v) if v else 0.0

    for seconds, x, y, w in legs + [(0.02, 0, 0, 0)]:
        for _ in range(round(seconds * 50)):
            samples.append(
                [
                    1_000_000_000 + len(samples) * 20_000_000,
                    [axis(y / 0.8), axis(x), -1.0, axis(w / 3.1415), 0.0, -1.0],
                    [0] * 10,
                ]
            )
    path.mkdir()
    raw = json.dumps(samples).encode()
    (path / "joy.json").write_bytes(raw)
    dump(
        path / "joy-source.json",
        {
            "frames": len(samples),
            "sha256": hashlib.sha256(raw).hexdigest(),
            "source": name,
            "standing_trot_enable": True,
        },
    )
    return path


def dump(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def environment(path, domain, seed=0):
    if not 80 <= domain <= 120:
        raise ValueError("use an unused isolated ROS domain 80..120")
    partition = f"tuning_{os.getpid()}_{domain}"
    env = dict(
        os.environ,
        ROS_DOMAIN_ID=str(domain),
        ROS_LOCALHOST_ONLY="1",
        ROS_LOG_DIR=str(path / "ros"),
        IGN_PARTITION=partition,
        GZ_PARTITION=partition,
        CUSTOM_DOG_TUNING_CACHE="1",
        # Common stance phase per seed, including a late-entry stress case.
        CUSTOM_DOG_TUNING_START_MS=str(6160 + (seed % 3) * 100),
        OPENBLAS_NUM_THREADS="1",
        OMP_NUM_THREADS="2",
        ROS2CLI_DISABLE_DAEMON="1",
    )
    env.pop("CUSTOM_DOG_CYCLE_TRACE_DIR", None)
    env.pop("CUSTOM_DOG_WBC_REPLAY", None)
    if env.pop("CUSTOM_DOG_TUNING_TRACE_WBC", "") == "1":
        trace = path / "trace"
        trace.mkdir(mode=0o700)
        env.update(CUSTOM_DOG_CYCLE_TRACE_DIR=str(trace), CUSTOM_DOG_WBC_REPLAY="1")
    env.pop("ROS_DISCOVERY_SERVER", None)
    return env


def simulate(path, source, env, motor, engine, imu, seed):
    # Check the domain before starting anything. The replay has its own second
    # interlock requiring advancing physics, PASSIVE and Gazebo diagnostics.
    subprocess.run(
        ["/usr/bin/python3", str(Path(__file__).with_name("preflight.py"))],
        check=True,
        env=env,
        timeout=10,
    )
    cmd = [
        str(DOG / "scripts/run_fortress.sh"),
        "partition:=" + env["IGN_PARTITION"],
        "gui:=false",
        "legacy_joy_layout:=true",
        "mpc_solver_threads:=3",
        "controllers_file:=" + str(path / "controllers.yaml"),
        "simulation_imu_rate_hz:=200.0",
        "simulation_command_delay_s:=" + str(motor["delay_ms"] / 1000),
    ]
    for key in ("coulomb", "viscous"):
        cmd.append(f"simulation_{key}_friction:=" + " ".join(map(str, motor[key])))
    if engine == "mujoco":
        from mj import command

        cmd = command(path, motor)
    if imu:
        if engine == "gazebo":
            cmd.extend(
                [
                    "measurement_scenario:=imu",
                    "measurement_file:=" + str(imu.resolve()),
                    "measurement_seed:=" + str(seed),
                ]
            )
        else:
            import numpy as np

            generate = runpy.run_path(str(DOG / "launch/simulation_measurements.py"))["prepare"]
            generate(imu, path, "imu", seed)
            np.load(path / "imu.npy", allow_pickle=False).astype("=f8").tofile(path / "imu.bin")
            cmd.append(str(path / "imu.bin"))
    with (path / "launch.log").open("w") as log, (path / "replay.log").open("w") as replay:
        proc = subprocess.Popen(
            cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True
        )
        try:
            player = subprocess.Popen(
                [
                    "/usr/bin/python3",
                    str(ROOT / "tools/replay_fortress_joy.py"),
                    str(path / "results"),
                    "--input-dir",
                    str(source),
                    "--forward-cap",
                    "1.0",
                    "--max-horizontal-speed",
                    "0.85",
                    "--start-sim-s",
                    str(int(env["CUSTOM_DOG_TUNING_START_MS"]) / 1000),
                    "--final-hold",
                    "1.5",
                ],
                stdout=replay,
                stderr=subprocess.STDOUT,
                env=env,
            )
            try:
                deadline = time.monotonic() + 180
                while player.poll() is None:
                    if proc.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError(f"plant exited or timed out: see {path}/launch.log")
                    time.sleep(0.1)
                return player.returncode
            finally:
                if player.poll() is None:
                    player.kill()
                    player.wait()
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                if proc.poll() is not None:
                    break
                if sig == signal.SIGINT:
                    # ros2 launch propagates SIGINT to its children itself.
                    proc.send_signal(sig)
                else:
                    os.killpg(proc.pid, sig)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    continue


def prepare(path, name, seed, values):
    from parameters import render

    path.mkdir(parents=True)
    source = scenario(path / "input", name)
    config = baseline()
    task = render(config[NODE]["ros__parameters"], (DOG / "config/nmpc/task.info").read_text(), values)
    (path / "task.info").write_text(task)
    config[NODE]["ros__parameters"]["task_file"] = str(path / "task.info")
    (path / "controllers.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
    model = motors(seed)
    dump(path / "motor.json", model)
    return source, model


def evaluate(path, engine, name, seed, values, domain, imu=None):
    from score import score

    path = path.resolve()
    source, motor = prepare(path, name, seed, values)
    env = environment(path, domain, seed)
    locks = ROOT / ".cache/tuning"
    locks.mkdir(parents=True, exist_ok=True)
    with (locks / f"domain-{domain}").open("a") as domain_lock:
        fcntl.flock(domain_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        start = time.monotonic()
        status = simulate(path, source, env, motor, engine, imu, seed)
        duration = time.monotonic() - start
    if not (path / "results/result.json").is_file():
        raise RuntimeError(f"no result in {path}, see launch.log/replay.log")
    # The shared replay reader names its original Fortress backend. Attach
    # the actual engine to the raw report too, including on failed episodes.
    file = path / "results/result.json"
    raw = json.loads(file.read_text())
    raw.update(
        plant=engine,
        comparison_scope=f"Isolated {engine} physics, simulated feedback and motor requests.",
    )
    dump(file, raw)
    row = score(path)
    if row["passed"] and row["physics_motion_peak"] is None:
        raise RuntimeError("missing tuning peak trace, rebuild simulator and controller plugins")
    if status and row["passed"]:
        raise RuntimeError("unexpected simulator exit")
    row.update(
        imu=str(imu) if imu else None,
        engine=engine,
        scenario=name,
        seed=seed,
        parameters=values,
        wall_s=duration,
        directory=str(path),
    )
    dump(path / "metrics.json", row)
    print(path.name, row["passed"], row.get("cost"), row.get("error", ""), flush=True)
    return row
