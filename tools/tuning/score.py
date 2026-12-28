"""Common flat-ground evaluation. Compare independent simulated state to raw gated Joy."""

import json
import re

import numpy as np


def rms(x):
    return np.sqrt(np.mean(np.square(x)))


def table(file, cols):
    arr = np.genfromtxt(file, delimiter=",", names=True, usecols=cols)
    a = np.column_stack([arr[name] for name in cols])
    if len(a) < 2 or not np.isfinite(a).all():
        raise ValueError(f"bad telemetry in {file}")
    return a


def feet(q):
    # 93c59ae point-foot URDF, FR FL RR RL, hip X then thigh/calf Y.
    h, t, k = q.reshape(-1, 4, 3).transpose(2, 0, 1)
    side = np.array([-1.0, 1.0, -1.0, 1.0])
    fore = np.array([1.0, 1.0, -1.0, -1.0])

    def point(x, z):
        return np.stack(
            (
                x + fore * 0.185,
                side * (0.055 + 0.08415 * np.cos(h)) - z * np.sin(h),
                0.00018264 + 0.08415 * side * np.sin(h) + z * np.cos(h),
            ),
            axis=-1,
        )

    x, z = -0.213 * np.sin(t), -0.213 * np.cos(t)
    return point(x - 0.20756 * np.sin(t + k), z - 0.20756 * np.cos(t + k)), point(x, z)


def mirror_errors(segments):
    # Only compare opposite, matched, pure lateral commands.
    if len(segments) != 2:
        return None
    a, b = (np.array(item["target"]) for item in segments)
    if abs(a[1]) < 0.01 or not np.allclose(a, -b, atol=1e-4) or np.linalg.norm(a[[0, 2]]) > 1e-4:
        return None
    left, right = (np.array(item["actual"]) for item in segments)
    return {
        "speed_gap_mps": abs(left[1] + right[1]),
        "longitudinal_drift_mps": (abs(left[0]) + abs(right[0])) / 2,
        "yaw_gap_rad_s": abs(left[2] + right[2]),
    }


def load_metrics(qp):
    # FR FL RR RL model forces, never measured foot forces.
    total = qp.sum(axis=1)
    rear = qp[:, 2:].sum(axis=1) / np.maximum(total, 1.0)
    return rms(total / (15.15 * 9.81) - 1.0), np.percentile(rear, 5)


def transition_metrics(t, support, ff, qp, reference):
    """Raw QP output near actual WBC support changes, not delayed motor effort."""
    changes = np.flatnonzero(np.diff(support) != 0) + 1
    if not len(changes):
        return None
    jump = abs(np.diff(ff, axis=0, prepend=ff[:1]))
    events = []
    for index in changes:
        # Reject telemetry holes rather than treating an 8 ms jump as one tick.
        left, right = np.searchsorted(t, t[index] + np.array([-0.020001, 0.020001]))
        if left == 0 or right >= len(t) or np.max(np.diff(t[left - 1 : right])) > 0.0045:
            continue
        local = slice(left, right)
        row, joint = np.unravel_index(jump[local].argmax(), jump[local].shape)
        row += left
        events.append(
            {
                "time_s": float(t[index]),
                "from": int(support[index - 1]),
                "to": int(support[index]),
                "offset_ms": round(1000 * (t[row] - t[index]), 3),
                "joint": int(joint),
                "before_nm": float(ff[row - 1, joint]),
                "after_nm": float(ff[row, joint]),
                "jump_nm": float(jump[row, joint]),
                "fz_jump_n": float(np.max(abs(qp[left:right] - qp[left - 1 : right - 1]))),
                "boundary_jump_nm": float(jump[index].max()),
                "qp_fz_peak_n": float(qp[local].max()),
                "qp_fz_error_n": float(np.max(abs(qp[local] - reference[local]))),
            }
        )
    if not events:
        return None
    return {
        "changes": len(changes),
        "covered": len(events),
        "fz_jump_p95_n": float(np.percentile([e["fz_jump_n"] for e in events], 95)),
        "fz_error_p95_n": float(np.percentile([e["qp_fz_error_n"] for e in events], 95)),
        "jump_p95_nm": float(np.percentile([e["jump_nm"] for e in events], 95)),
        "worst": max(events, key=lambda e: e["jump_nm"]),
    }


def reference_metrics(t, policy, valid, target, dq_target, policy_q_model):
    # 93c59ae ModelValidator: Pinocchio FL FR RL RR to SDK FR FL RR RL.
    slots = [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8]
    diagonal = np.isin(policy, [6, 9]) & (valid > 0)
    dt = np.diff(t)
    keep = diagonal[1:] & diagonal[:-1] & (dt <= 0.0045) & (dt > 0)
    if not keep.any():
        return None
    gap = target[diagonal] - policy_q_model[diagonal][:, slots]
    residual = (
        np.diff(target, axis=0)[keep] / dt[keep, None] - 0.5 * (dq_target[1:] + dq_target[:-1])[keep]
    )
    return {
        "policy_to_command_rms_rad": rms(gap),
        "policy_to_command_abs_p95_rad": np.percentile(abs(gap), 95),
        "command_velocity_residual_rms_rad_s": rms(residual),
    }


def score(path):
    folder = path / "results"
    report = json.loads((folder / "result.json").read_text())
    if not report["passed"] or report["final_mode"] != "MPC_STANCE":
        return {"passed": False, "error": report.get("error", "incomplete episode")}
    physics = table(
        folder / "physics.csv", ["time_s", "x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw"]
    )
    t, x, y, z, vx, vy, _vz, roll, pitch, yaw = physics.T
    joy = table(folder / "published-joy.csv", ["sim_time", "vx_mps", "vy_mps", "yaw_rad_s"])
    data = table(
        folder / "controller.csv",
        ["time_s", "valid", "policy_sequence"]
        + [f"{field}_{i}" for field in ("q", "q_cmd", "dq", "simulated_effort") for i in range(12)]
        + [f"qp_fz_{i}" for i in range(4)]
        + ["policy_mode", "wbc_support"]
        + [f"wbc_ff_{i}" for i in range(12)]
        + [f"desired_fz_{i}" for i in range(4)]
        + [f"{field}_{i}" for field in ("dq_cmd", "policy_q_model") for i in range(12)],
    )
    tc = data[:, 0]
    for times in (t, tc):
        dt = np.diff(times)
        if (
            dt.min() <= 0
            or dt.max() > 0.025
            or times[0] > joy[0, 0] + 0.025
            or times[-1] < joy[-1, 0] + 1.0
            or len(dt) < 230 * (times[-1] - times[0])
        ):
            return {"passed": False, "error": "telemetry gap"}
    log = (path / "launch.log").read_text(errors="replace")
    stats = re.findall(r"Motor physics cumulative stats: sim_time=([\d.]+).*?peak_ratio=([\d.]+)", log)
    if not stats or float(stats[-1][0]) < joy[-1, 0]:
        return {"passed": False, "error": "missing physical torque statistics"}
    peak = max(float(s[1]) for s in stats)
    # Same order as controller.csv selection above. Policy and WBC support
    # are distinct, especially during stopping.
    widths = [12, 12, 12, 12, 4, 1, 1, 12, 4]
    q, target, dq, tau, qp, policy, support, ff, desired, dq_target, policy_q = np.split(
        data[:, 3:], np.cumsum(widths + [12]), axis=1
    )
    phase = transition_metrics(tc, support[:, 0], ff, qp, desired)
    load_rms, rear_p05 = load_metrics(qp)
    trotting = np.flatnonzero(np.isin(policy[:, 0], [6, 9]) & (tc >= joy[0, 0]))
    if not len(trotting):
        return {"passed": False, "error": "no trot policy"}
    first_step = tc[trotting[0]] - joy[0, 0]
    foot, knee = feet(q)
    foot_error = rms(np.linalg.norm(foot - feet(target)[0], axis=2))
    r, p = np.interp(tc, t, roll), np.interp(tc, t, pitch)
    up = np.stack((-np.sin(p), np.cos(p) * np.sin(r), np.cos(p) * np.cos(r)), axis=1)

    def height(points):
        return np.einsum("njk,nk->nj", points, up) + np.interp(tc, t, z)[:, None]

    clearance = height(knee)[:, 2:].min()
    fz = height(foot)
    landed = (fz[1:] <= 0.028) & (fz[:-1] > 0.028)
    approach = (-np.diff(fz, axis=0) / np.diff(tc)[:, None])[landed]
    if len(approach) < 4:
        return {"passed": False, "error": "insufficient descending foot crossings"}
    impact = np.percentile(approach, 95)
    # Include all transient errors. Truncate quiet terminal padding.
    mask = t <= joy[-1, 0] + 1.0
    ref = joy[np.maximum(0, np.searchsorted(joy[:, 0], t, side="right") - 1), 1:].copy()
    ref[t > joy[-1, 0]] = 0.0
    measured = np.column_stack(
        (
            vx * np.cos(yaw) + vy * np.sin(yaw),
            -vx * np.sin(yaw) + vy * np.cos(yaw),
            np.gradient(np.unwrap(yaw), t),
        )
    )
    tracking = rms(np.linalg.norm(((measured - ref) * [1, 1, 0.25])[mask], axis=1))
    moving = np.linalg.norm(ref, axis=1) > 0.01
    transitions = np.flatnonzero(np.diff(np.r_[False, moving, False].astype(int)))
    segments, stops, stop_heights, reverse_stops = [], [], [], []
    violations = []
    for a, b in transitions.reshape(-1, 2):
        # A short final stick deflection also has a release even though it
        # gives no steady-state speed sample. Do not lose that stop window.
        if b >= len(t):
            return {"passed": False, "error": "no neutral tail"}
        end = min(len(t), np.searchsorted(t, t[b] + 1.5))
        if not moving[b:end].any() and t[end - 1] - t[b] >= 1.4:
            stops.append(float(np.hypot(x[b:end] - x[b], y[b:end] - y[b]).max()))
            stop_heights.append(float(z[b:end].min()))
            if ref[b - 1, 0] < -0.01:
                reverse_stops.append(stops[-1])
        if t[b - 1] - t[a] < 0.75:
            continue
        late = slice(a + (b - a) // 2, b)
        projection = (measured[late] * ref[late]).sum() / np.square(ref[late]).sum()
        segments.append(
            {
                "target": ref[late].mean(0).tolist(),
                "actual": measured[late].mean(0).tolist(),
                "projection": float(projection),
            }
        )
        if projection < 0.35:
            violations.append("insufficient motion")
    if report["capture"]["source"] in ("short", "side", "side_right", "mixed") and (
        len(segments) != 2 or len(stops) != 2 or report["trot_entries"] < 2
    ):
        violations.append("incomplete stop and restart")
    if not segments or not stops:
        violations.append("missing motion/stop")
    stop = max(stops, default=0.0)
    diag = [json.loads(line) for line in (folder / "diagnostics.jsonl").read_text().splitlines()]

    def percentile(key):
        return np.percentile([float(d[key]) for d in diag], 95)

    zerr, tilt = rms(z[mask] - 0.32), rms(np.hypot(roll, pitch)[mask])
    slew = np.percentile(abs(np.diff(tau, axis=0) / np.diff(tc)[:, None]), 99)
    power = np.abs(tau * dq).sum(axis=1).mean()
    motion_peak = float(np.max(abs(tau) / np.tile([23.7, 23.7, 45.0], 4)))
    windows = re.findall(
        r"Tuning motor peak: end_ms=(\d+) peak_ms=(\d+) joint=(\d+) ratio=([\d.]+)", log
    )
    # Legacy archives have only the controller-rate motion sample.
    if windows and int(windows[-1][0]) * 0.001 < joy[-1, 0] + 1.0:
        violations.append("incomplete physical peak trace")
    physical_motion = float(windows[-1][3]) if windows else None
    worst_motion = max(physical_motion or 0.0, motion_peak)
    peak = max(peak, worst_motion)
    mirror = mirror_errors(segments)
    symmetry = 0.0
    if mirror:
        symmetry = (
            mirror["speed_gap_mps"] / 0.03
            + mirror["longitudinal_drift_mps"] / 0.04
            + mirror["yaw_gap_rad_s"] / 0.2
        ) / 3
    reverse_stop = max(reverse_stops, default=None)
    support_penalty = (
        load_rms / 0.2
        + max(0.0, 0.35 - rear_p05) / 0.15
        + max(0.0, 0.31 - min(stop_heights, default=0.32)) / 0.02
        + max(0.0, 0.14 - clearance) / 0.05
    ) / 4
    if peak > 1.0 or "Motor requested effort threshold crossing" in log:
        violations.append("torque")
    if height(knee).min() < 0.04 or z.min() < 0.24:
        violations.append("knee or base clearance")
    if (data[:, 1] != 1).any() or any(d["mode"] == "FAULT" for d in diag):
        violations.append("controller")
    if (q < np.tile([-1.0472, -1.5708, -2.8274333882], 4)).any() or (
        q > np.tile([1.0472, 3.4907, -0.83775804096], 4)
    ).any():
        violations.append("joint limit")
    terms = {
        "tracking": 0.20 * tracking / 0.15,
        "height": 0.09 * zerr / 0.015,
        "tilt": 0.09 * tilt / 0.05,
        "support": 0.12 * support_penalty,
        "foot": 0.05 * foot_error / 0.03,
        "approach": 0.06 * impact / 0.5,
        "torque": 0.11 * worst_motion / 0.6
        + 0.04 * slew / 1000
        + 0.10 * (max(0.0, peak - 0.75) / 0.15) ** 2,
        "stopping": 0.10 * stop / 0.10,
        "reverse_stop": 0.10 * (reverse_stop or 0.0) / 0.10,
        "lateral_symmetry": 0.10 * symmetry,
        "power": 0.04 * power / 100,
    }
    if not np.isfinite(sum(terms.values())):
        return {"passed": False, "error": "non-finite objective"}
    timing = re.findall(r"physics_s=([.\d]+) update_s=([.\d]+)", log)
    load = re.search(r"CppAD models ready .*? in ([\d.e+-]+) s", log)
    return {
        "passed": not violations,
        "error": ", ".join(violations),
        "cost": sum(terms.values()),
        "terms": terms,
        "score_version": 2,
        "wbc_transitions": phase,
        "reference": reference_metrics(tc, policy[:, 0], data[:, 1], target, dq_target, policy_q),
        "first_step_s": first_step,
        "start_sim_s": joy[0, 0],
        "reverse_stop_m": reverse_stop,
        "mirror": mirror,
        "qp_load_rms": load_rms,
        "qp_rear_share_p05": rear_p05,
        "physics_motion_peak": physical_motion,
        "peak_joint": int(windows[-1][2]) if windows else None,
        "peak_elapsed_s": int(windows[-1][1]) * 0.001 - joy[0, 0] if windows else None,
        "stop_z_min": stop_heights,
        "sampled_motion_peak": motion_peak,
        "physics_s": float(timing[-1][0]) if timing else None,
        "controller_s": float(timing[-1][1]) if timing else None,
        "stats_end_s": float(stats[-1][0]),
        "model_load_s": float(load[1]) if load else None,
        "tracking_rmse": tracking,
        "z_min": z.min(),
        "z_mean": z.mean(),
        "z_std": z.std(),
        "tilt_rms_deg": np.degrees(tilt),
        "rear_knee_min_m": clearance,
        "foot_rmse_m": foot_error,
        "approach_p95_mps": impact,
        "peak_ratio": peak,
        "slew_p99_nm_s": slew,
        "power_abs_w": power,
        "stop_m": stops,
        "segments": segments,
        "sim_s": t[-1] - t[0],
        "policy_hz": np.count_nonzero(np.diff(data[:, 2])) / (tc[-1] - tc[0]),
        "mpc_p95_ms": percentile("mpc_solve_ms"),
        "wbc_p95_ms": percentile("wbc_solve_ms"),
    }
