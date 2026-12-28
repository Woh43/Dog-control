#!/usr/bin/env python3
"""Closed-loop replay of a sealed real Joy session on isolated Gazebo Fortress."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
import hashlib
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64MultiArray

DIRECTORY = Path(__file__).resolve().parent
sys.path.insert(0, str(DIRECTORY.parent / "src/custom_dog_control/scripts"))
from simulation_fortress_test import FortressAcceptance
from simulation_motion_guard import add_motion_safety_arguments

TRACKED_DIAGNOSTICS = (
    "attitude_slowdown", "attitude_stop_requested", "tilt_rate_rad_s",
    "stop_landing_tracking_assist", "stop_redistribute", "stop_descent_envelope_m",
    "shaped_swing_legs", "stance_com_error_m", "stance_start_check",
    "stance_front_qp_ratio", "stance_support_recovery", "parked_recovery_trial",
    "wbc_parked_load_balanced", "turn_sag_limited", "rear_knee_clearance_est_m", "park_forward_shift_m",
    "stop_priority_leg", "stop_qp_load_ratio", "stop_qp_supported_s", "stop_weak_tripod_s",
    "stop_tripod_evidence_s", "reverse_restricted", "attitude_recovering", "turn_cap_rad_s",
    "stance_lateral_error_m", "park_lateral_shift_m",
    "stop_attitude_rebalance", "stop_probe_evidence_s", "reverse_wait_neutral", "reverse_block_reason", "wbc_lift_status", "wbc_unallocated_load_n",
    "wbc_transfer_compute_us", "imu_innovation_rad", "policy_nominal_fz_n","mpc_policy_age_s","mpc_solve_ms","mpc_solve_p99_ms","wbc_solve_ms","wbc_reference_fz_n",
    "gait_last_start_cancel_ros_s","wbc_stance_forward_correction_mps2","wbc_stance_anchor_active","motion_height_stop_requested","wbc_contact_force_ramp_s",
    "mode", "gait_transition", "parking_steps_active", "parking_diagonals_started", "gait_last_request", "gait_last_request_ros_s",
    "gait_last_confirmation_ros_s", "policy_mode", "wbc_support_mode", "wbc_valid",
    "wbc_consecutive_failures", "trot_enabled", "requested_vx_mps", "requested_vy_mps",
    "requested_yaw_rad_s", "governed_vx_mps", "governed_vy_mps", "governed_yaw_rad_s",
    "submitted_vx_mps", "submitted_vy_mps", "submitted_yaw_rad_s", "reverse_recovery_active",
    "base_z_m", "base_roll_rad", "base_pitch_rad", "wbc_stop_height_reference_m",
    "quiet_stance_plane_slope_xy", "motion_height_recovery_active", "motion_height_stop_requested",
    "motion_height_stance_baseline_m", "nmpc_evaluated_base_z_m", "wbc_task_base_az_mps2",
    "wbc_qp_base_az_mps2", "wbc_qp_base_az_residual_mps2", "wbc_qp_fz_n", "controller_fault_reason", "gait_pending_dwell_started_ros_s",
    "wbc_stance_anchor_active", "wbc_anticipatory_height_active", "anchored_stance_blend", "anchored_stance_reference_z_m",
)
GROUPS = {
    "nominal_fz": slice(297,301),
    "q": slice(14, 26),
    "dq": slice(26, 38),
    "simulated_effort": slice(38, 50),
    "wbc_ff": slice(122, 134),
    "q_cmd": slice(146, 158),
    "dq_cmd": slice(158, 170),
    "kp": slice(170, 182),
    "kd": slice(182, 194),
    "load_fraction": slice(311, 315),
    "qp_fz": slice(301, 305),
    "desired_fz": slice(305, 309),
    # Centroidal state starts at 50. Joint slots follow Pinocchio model order.
    "policy_q_model": slice(62, 74),
}
TRACE_HEAD = dict(time_s=0, mode=1, policy_mode=2, policy_sequence=3, valid=13,
                  transfer_active=310, wbc_support=315, estimated_z_m=9)


def stamp_seconds(header):
    stamp = header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def normalize(value):
    magnitude = min(1.0, abs(value))
    return math.copysign(max(0.0, (magnitude - 0.08) / 0.92), value)


def travel_speed(axis, limit, minimum):
    """Mirror MapJoystickInput including its float32 travel threshold."""
    speed = axis * limit
    if abs(speed) >= minimum or speed == 0.0:
        return speed
    return math.copysign(minimum, speed) if minimum - abs(speed) <= 1e-7 else 0.0


class ReplayAcceptance(FortressAcceptance):
    def __init__(self, args, files):
        self.active_replay = False
        self.replay_diagnostics = []
        self.physics_csv = csv.writer(files["physics"])
        self.physics_csv.writerow(("time_s", "x", "y", "z", "qx", "qy", "qz", "qw",
                                   "vx", "vy", "vz", "roll", "pitch", "yaw"))
        self.controller_csv = csv.writer(files["controller"])
        self.controller_csv.writerow([*TRACE_HEAD, *(
            f"{group}_{j}" for group, columns in GROUPS.items()
            for j in range(columns.stop - columns.start)
        )])
        self.diag_file = files["diagnostics"]
        super().__init__(args)
        self.create_subscription(
            Float64MultiArray, "/nmpc_wbc_controller/simulation_control_trace",
            self.on_trace, qos_profile_sensor_data,
        )

    def on_diagnostics(self, message):
        count = self.diag_sequence
        super().on_diagnostics(message)
        if self.active_replay and self.diag_sequence != count:
            details = {key: self.latest[key] for key in TRACKED_DIAGNOSTICS if key in self.latest}
            details.update({key: value for key, value in self.latest.items()
                            if any(label in key for label in ("recovery","extra_limit","anchor","anticip","sag","probe_fraction"))})
            record = {"time_s": stamp_seconds(message.header), **details}
            self.replay_diagnostics.append(record)
            self.diag_file.write(json.dumps(record) + "\n")

    def on_truth(self, message):
        super().on_truth(message)
        if not self.active_replay:
            return
        orient = message.pose.pose.orientation
        self.physics_csv.writerow([
            stamp_seconds(message.header), self.truth["x"], self.truth["y"], self.truth["z"],
            orient.x, orient.y, orient.z, orient.w, *(self.truth[key] for key in
                ("vx", "vy", "vz", "roll", "pitch", "yaw")),
        ])

    def on_trace(self, message):
        if self.active_replay and len(message.data) >= 318:
            data = message.data
            self.controller_csv.writerow([*(data[i] for i in TRACE_HEAD.values()), *(
                value for columns in GROUPS.values() for value in data[columns]
            )])

    def publish_recorded(self, axes, buttons):
        if not self.simulation_verified or self.hardware_id != "gazebo":
            raise RuntimeError("Fortress preflight required before replay")
        if len(axes) != 6 or len(buttons) < 8 or any(v for j, v in enumerate(buttons) if j not in (0, 2)):
            raise RuntimeError("unexpected mode request in captured Joy")
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = axes
        msg.buttons = buttons
        u = -normalize(msg.axes[1])
        vx = (travel_speed(u, self.joy_limits[0], self.joy_forward_min) if u >= 0 else
              travel_speed(u, self.joy_reverse_limit, self.joy_reverse_min))
        vy = travel_speed(-normalize(axes[0]), self.joy_limits[1], self.joy_lateral_min)
        yaw = -normalize(axes[3]) * self.joy_limits[2]
        self.motion_guard.set_command(vx, vy)
        self.joy_publisher.publish(msg)
        return vx, vy, yaw

    def spin_checked(self, active=False):
        rclpy.spin_once(self, timeout_sec=0.03)
        self.check_telemetry(active)


def run(node, samples, report, out):
    node.wait_ready()
    start = node.seconds()
    while node.seconds() - start < 0.60:
        node.publish(button=7)
        node.spin_checked()
    if node.latest.get("requires_recalibration") != "false":
        raise RuntimeError("simulated calibration gate did not finish")
    node.wait_mode("MPC_STANCE", 20.0, button=0)
    # Extend the normal standstill checks instead of creating a short extra
    # phase which may be too brief to collect three diagnostic messages.
    def settle(name, minimum, align):
        duration = minimum
        if align and node.args.start_sim_s is not None:
            duration = max(minimum, node.args.start_sim_s - node.seconds())
        node.hold(name, duration, "MPC_STANCE")

    enable = report["capture"].get("standing_trot_enable")
    settle("settle_before_replaying_real_joy", 2.8, not enable)
    if enable:
        start = node.seconds()
        while node.seconds() - start < .15:
            node.publish(button=2)
            node.spin_checked()
        settle("settle_after_gait_enable", .4, True)
    if node.args.start_sim_s is not None:
        # Keep the stance clock running. Do not align on the observed first step,
        # which would remove real gait-entry latency from the objective.
        if abs(node.seconds() - node.args.start_sim_s) > 0.016:
            raise RuntimeError("missed simulation input phase")
    base = node.seconds()
    times = [(frame[0] - samples[0][0]) * 1e-9 for frame in samples]
    report["replay_start_sim_s"] = base
    report["joy_limits_x_y_yaw"] = node.joy_limits
    report["joy_reverse_limit_mps"] = node.joy_reverse_limit
    report["joy_reverse_min_mps"] = node.joy_reverse_min
    report["joy_forward_min_mps"] = node.joy_forward_min
    report["joy_lateral_min_mps"] = node.joy_lateral_min
    report["input_span_sim_s"] = times[-1]
    node.active_replay = True
    held_since = None
    sample_index = 0
    last_neutral = -1.0
    last_sim = base
    last_wall_advance = last_progress = time.monotonic()
    last_report = 0.0
    policy_modes = set()
    with (out / "published-joy.csv").open("w", newline="") as stream:
        published = csv.writer(stream)
        published.writerow(("sim_time", "target_time", "source_ns", "vx_mps", "vy_mps", "yaw_rad_s"))
        while rclpy.ok():
            now = node.seconds()
            elapsed = now - base
            while sample_index < len(samples) and times[sample_index] <= elapsed + 1e-8:
                source_ns, axes, buttons = samples[sample_index]
                command = node.publish_recorded(axes, buttons)
                relative = times[sample_index]
                published.writerow((now, base + relative, source_ns, *command))
                sample_index += 1
                report["input_frames_published"] = sample_index
                report["max_replay_lateness_sim_s"] = max(report.get("max_replay_lateness_sim_s", 0.0),
                                                         elapsed - relative)
            if sample_index == len(samples) and now - last_neutral >= 0.012:
                node.publish()
                last_neutral = now

            node.spin_checked(active=True)
            if node.mode not in ("MPC_STANCE", "MPC_TROT"):
                raise RuntimeError(f"unexpected {node.mode} after stand-up")
            policy_modes.add(node.latest.get("policy_mode", "unknown"))
            if node.latest.get("wbc_valid") != "true":
                raise RuntimeError("WBC rejected an active simulation update")
            final_stance = (sample_index == len(samples) and node.mode == "MPC_STANCE"
                            and node.latest.get("wbc_support_mode") == "15"
                            and node.latest.get("policy_mode") == "15"
                            and node.latest.get("gait_transition") == "NONE")
            if final_stance:
                if held_since is None:
                    held_since = now
                if now - held_since >= node.args.final_hold:
                    report["final_hold_sim_s"] = now - held_since
                    break
            else:
                held_since = None
            if now > last_sim:
                last_wall_advance = time.monotonic()
                last_sim = now
            if time.monotonic() - last_wall_advance > 20.0:
                raise RuntimeError("simulation clock stalled")
            if elapsed > times[-1] + node.args.final_hold + 10.0:
                raise RuntimeError("four-support stand did not complete after final neutral")
            if time.monotonic() - last_progress > 5.0:
                last_progress = time.monotonic()
                if elapsed > last_report + 0.5:
                    last_report = elapsed
                    print(f"Joy replay {elapsed:.3f} s, {sample_index}/{len(samples)} frames, {node.mode}", flush=True)

    report["sampled_policy_modes"] = sorted(policy_modes)
    report["trot_entries"] = sum(row["mode"] == "MPC_TROT" for row in node.mode_history)
    if sample_index != len(samples):
        raise RuntimeError("incomplete capture replay")
    if not node.args.quiet and not {"6", "9"} <= policy_modes:
        raise RuntimeError("did not see both Trot diagonals")
    if node.args.quiet and report["trot_entries"]:
        raise RuntimeError("neutral stationary replay unexpectedly entered Trot")
    if report["max_replay_lateness_sim_s"] > 0.022:
        raise RuntimeError("Joy publication lag exceeded one policy period plus 2 ms")
    report["passed"] = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("--forward-cap", type=float, required=True)
    parser.add_argument("--input-dir", type=Path, required=True)
    parser.add_argument("--quiet", action="store_true",
                        help="Replay only the initial centered-stick window and hold it")
    parser.add_argument("--final-hold", type=float, default=3.0)
    parser.add_argument("--start-sim-s", type=float)
    add_motion_safety_arguments(parser)
    args = parser.parse_args()
    if args.start_sim_s is not None and not 0. < args.start_sim_s < 120.:
        parser.error("invalid simulation input time")
    domain = int(os.environ["ROS_DOMAIN_ID"])
    if not 80 <= domain <= 120 or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        parser.error("the runner requires an explicit isolated ROS domain 80–120 and localhost-only DDS")
    args.truth_topic, args.legacy_joy = "/ground_truth/odom", True
    args.startup_timeout, args.telemetry_timeout, args.wall_factor = 300.0, 12.0, 100.0
    args.min_height, args.max_height, args.max_tilt = 0.18, 0.42, math.radians(33)
    args.joy_limit_x = args.forward_cap
    raw = (args.input_dir / "joy.json").read_bytes()
    capture = json.loads((args.input_dir / "joy-source.json").read_text())
    if hashlib.sha256(raw).hexdigest() != capture["sha256"]:
        parser.error("Joy source hash mismatch")
    samples = json.loads(raw)
    if not samples or len(samples) != capture["frames"]:
        parser.error("empty or incomplete capture")
    previous = -1
    for ns, axes, buttons in samples:
        if (ns <= previous or len(axes) != 6 or not all(math.isfinite(x) and abs(x) <= 1 for x in axes)
                or len(buttons) < 8 or any(buttons)):
            parser.error("require ordered, bounded, button-free legacy Joy data")
        previous = ns
    if args.quiet and any(abs(axes[i]) > .08 for _, axes, _ in samples for i in (0,1,3)):
        parser.error("quiet test requires a centered stick")
    args.out.mkdir(parents=True,exist_ok=False)
    report = {"passed": False, "quiet_only": args.quiet, "selected_input_frames": len(samples),
              "last_source_frame_ns": samples[-1][0],
              "capture": capture,
              "comparison_scope": "Isolated flat Gazebo Fortress; recorded input, simulated joint effort and trajectory."}
    rclpy.init(args=[])
    with (args.out / "physics.csv").open("w", newline="") as physics, \
         (args.out / "controller.csv").open("w", newline="") as controller, \
         (args.out / "diagnostics.jsonl").open("w") as diagnostics:
        node = ReplayAcceptance(args, dict(physics=physics, controller=controller, diagnostics=diagnostics))
        try:
            run(node, samples, report, args.out)
        except (ValueError, RuntimeError, TypeError, KeyError) as error:
            report["error"] = str(error)
        finally:
            report["mode_history"] = node.mode_history
            report["final_mode"] = node.mode
            report["motion_safety"] = node.motion_guard.summary
            (args.out / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
            if report.get("error"):
                print(report["error"], file=sys.stderr, flush=True)
            node.destroy_node()
            rclpy.try_shutdown()
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
