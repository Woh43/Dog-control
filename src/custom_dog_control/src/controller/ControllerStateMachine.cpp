#include "custom_dog_control/controller/NmpcWbcController.hpp"

#include <algorithm>
#include <cmath>

#include "custom_dog_control/control/JointCommandUtils.hpp"

namespace custom_dog_control {
namespace {

constexpr double kStopHeightMaxSpeedMps = 0.08;
constexpr double kStopHeightMaxAccelerationMps2 = 0.6;

// 归一化时间超过两端时不外插；三次曲线在起止点的导数为零。
double SmoothStep(double x) {
  x = std::clamp(x, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

}  // namespace

// 所有模式进入动作集中在此处。同模式请求不重置计时器，否则起身/交接永远无法完成。
void NmpcWbcController::TransitionTo(
    OperatingMode next, double now_seconds) {
  if (mode_ == next) {
    return;
  }
  const OperatingMode previous = mode_;
  if (!(host_total_torque_command_ && previous == OperatingMode::STAND_UP &&
        next == OperatingMode::MPC_STANCE)) {
    host_stance_handoff_start_ = {};
    host_stance_handoff_start_valid_ = false;
  }
  RCLCPP_INFO(
      get_node()->get_logger(), "Control mode %s -> %s",
      ToString(mode_).data(), ToString(next).data());
  mode_ = next;
  if (next != OperatingMode::STAND_RECOVERY) recovering_calf_.reset();
  if (next != OperatingMode::PASSIVE && next != OperatingMode::STAND_RECOVERY)
    completed_lie_down_ = false;
  if (next == OperatingMode::FAULT || next == OperatingMode::CALIBRATION) {
    prone_return_.Reset();
  } else if (next == OperatingMode::PASSIVE) {
    prone_return_.Cancel();
  }
  stance_fore_aft_hold_.Reset();
  stance_support_guard_.Reset();
  const bool parked = previous == OperatingMode::MPC_TROT && stance_height_recovery_.parked();
  if (stance_fore_aft_hold_enabled_ && (previous == OperatingMode::STAND_UP || parked) &&
      next == OperatingMode::MPC_STANCE && estimate_.valid) {
    stance_fore_aft_hold_.Capture(estimate_.foot_vertical, estimate_.position.x(),
                                 estimate_.position.y(), estimate_.euler_zyx.x());
  }
  if (next != OperatingMode::MPC_TROT) {
    parking_steps_.Reset();
    trot_height_reference_.Reset();
    stop_contact_transfer_.Reset();
    stop_ground_plane_.Reset();
    local_support_plane_.Reset();
    local_support_slope_.reset();
    qualified_ground_slope_.reset();
    stop_ground_stamp_s_ = -1.0;
    last_wbc_trot_diagonal_ = kStanceMode;
  }
  if (next != OperatingMode::MPC_STANCE) stance_height_recovery_.Reset();
  if (next == OperatingMode::PASSIVE || next == OperatingMode::CALIBRATION ||
      next == OperatingMode::FAULT) {
    simulation_effort_delay_.Reset();
    reverse_motion_guard_.Reset();
    motion_height_guard_.Reset();
    attitude_guard_.Reset();
    motion_height_recovery_.Reset();
    recovery_velocity_ = {};
  }
  if (next == OperatingMode::PASSIVE) {
    // A fresh active interval must not inherit an unfinished overspeed dwell.
    // FAULT can reach PASSIVE only through the explicit reset path below.
    safety_monitor_->Reset();
    controller_fault_reason_.clear();
  }
  state_entered_seconds_ = now_seconds;
  stand_up_ready_since_s_ = -1.0;
  if (next == OperatingMode::PASSIVE || next == OperatingMode::STAND_UP) {
    backend_->RequestGait(false);
    backend_->InvalidateObservation();
    last_policy_ = PolicySample{};
    policy_buffer_.writeFromNonRT(PolicySample{});
    last_target_update_seconds_ = -1.0;
    last_submitted_velocity_ = {};
    target_command_was_moving_ = false;
    trot_enabled_ = false;
    gait_transition_ = GaitTransition::NONE;
    gait_condition_since_seconds_ = -1.0;
    last_gait_dwell_started_ros_s_ = -1.0;
    last_gait_request_ros_s_ = -1.0;
    last_gait_confirmation_ros_s_ = -1.0;
    last_start_cancel_ros_s_ = -1.0;
  }
  if (next == OperatingMode::STAND_UP) {
    consecutive_wbc_failures_ = 0;
    const auto& limits = safety_monitor_->limits();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      stand_start_positions_[i] = std::clamp(
          joints_state_.position[i], limits.lower_position[i], limits.upper_position[i]);
    }
  } else if (next == OperatingMode::MPC_TROT) {
    // Discard the pre-confirmation ramp. The next fresh stick sample starts
    // at the configured forward minimum, without inheriting accumulated speed.
    limited_command_ = {};
  } else if (next == OperatingMode::MPC_STANCE) {
    // 固定站姿混合只用于起身 PD→WBC 的首次交接。
    // Trot 停车后重复混合会把已落地的脚拖回初始姿态，转向后尤其容易破坏平衡。
    stance_handoff_active_ = previous == OperatingMode::STAND_UP;
    consecutive_wbc_failures_ = 0;
    // Only the initial stand-up sets the default arming policy. A later
    // automatic stop preserves arming; an explicit A/STANCE request keeps it
    // disabled until X, even if a nonzero velocity command remains present.
    if (previous == OperatingMode::STAND_UP) {
      if (stance_recenter_) stance_height_recovery_.AfterStandUp();
      trot_enabled_ = !IsRealHardware() && !legacy_joy_layout_;
    } else if (previous == OperatingMode::MPC_TROT) {
      reverse_motion_guard_.FinishStop();
      motion_height_guard_.BeginStoppedRecovery(estimate_.position.z());
      motion_height_recovery_.Reset();
      limited_command_ = {};
      recovery_velocity_ = {};
    }
    backend_->RequestGait(false);
    // 起身 PD 会改变浮动基座位姿。接管时锚定实际达到的位置/朝向，
    // 避免追踪 Gazebo 尚未解除暂停时捕获的旧参考。
    backend_->SetVelocityCommand(VelocityCommand{}, true, true);
    last_submitted_velocity_ = {};
    last_target_update_seconds_ = now_seconds;
    target_command_was_moving_ = false;
    stance_anchor_xy_ = {estimate_.position.x(), estimate_.position.y()};
  } else if (next == OperatingMode::FAULT) {
    requires_recalibration_ = true;
    trot_enabled_ = false;
    gait_transition_ = GaitTransition::NONE;
    gait_condition_since_seconds_ = -1.0;
  }
}

// 主动起步与停车完成都要求新序号策略确认。非预期的对角支撑进入停车交接。
void NmpcWbcController::UpdateLocomotionSupervisor(
    double now_seconds, const VelocityCommand& command, const JoyInput& joy,
    const PolicySample& policy, bool policy_fresh, double dt) {
  const RequestedMode request =
      now_seconds - joy.stamp_seconds <= joy_timeout_s_
          ? joy.requested_mode
          : RequestedMode::NONE;
  if (prone_return_.pending()) {
    trot_enabled_ = false;
  } else if (request == RequestedMode::TROT &&
      (mode_ == OperatingMode::MPC_STANCE ||
       mode_ == OperatingMode::MPC_TROT)) {
    trot_enabled_ = true;
  } else if (request == RequestedMode::STANCE) {
    trot_enabled_ = false;
  }

  if (mode_ != OperatingMode::MPC_STANCE &&
      mode_ != OperatingMode::MPC_TROT) {
    gait_transition_ = GaitTransition::NONE;
    gait_condition_since_seconds_ = -1.0;
    return;
  }

  const auto request_gait = [&](bool trot) {
    backend_->RequestGait(trot, selected_velocity_intent_);
    gait_request_policy_sequence_ = policy.sequence;
    last_gait_dwell_started_ros_s_ = gait_condition_since_seconds_;
    last_gait_request_ros_s_ = now_seconds;
    last_gait_confirmation_ros_s_ = -1.0;
    last_gait_request_trot_ = trot;
    gait_transition_ = trot ? GaitTransition::STARTING_TROT : GaitTransition::STOPPING_TROT;
    gait_condition_since_seconds_ = -1.0;
  };

  // While standing, the slewed command can remain large for many samples
  // after release. A first step also needs live intent on the same axis.
  const auto& intent = selected_velocity_intent_;
  const auto live_axis = [](double ramp, double raw, double enter, double exit) {
    return std::abs(ramp) > enter && std::abs(raw) >= exit && raw * ramp > 0.0;
  };
  const auto& gates = trot_command_thresholds_;
  // Validate the current pose again before using the previous WBC sample.
  // Once unloading has begun, the front QP load is no longer a stance test.
  const bool start_permitted = !posture_recovery_ || mode_ != OperatingMode::MPC_STANCE ||
      (estimate_.valid && estimate_.foot_vertical.valid && dt > 0. && dt <= .020 &&
       StanceSupportGuard::GeometrySafe(estimate_.euler_zyx.y(), estimate_.foot_vertical.rear_knee_clearance_m) &&
       (gait_transition_ == GaitTransition::STARTING_TROT || stance_support_guard_.ready()));
  // Only a fresh selected stick can ask for continued stepping at zero speed.
  // A centered or stale stick still follows the regular parking path.
  const bool step_in_place = trot_enabled_ && intent.active && velocity_command_selector_.step_in_place();
  const bool wants_trot = start_permitted && !attitude_guard_.active() && trot_enabled_ && intent.active &&
      (step_in_place || live_axis(command.vx, intent.vx, gates.entry_speed_m_s, gates.exit_speed_m_s) ||
       live_axis(command.vy, intent.vy, gates.entry_speed_m_s, gates.exit_speed_m_s) ||
       live_axis(command.yaw, intent.yaw, gates.entry_yaw_rate_rad_s, gates.exit_yaw_rate_rad_s));
  // Cancellation and a fresh diagonal policy can cross in either order.
  // WBC executes that diagonal this cycle: park from it and requalify each
  // returning foot before the previous standing anchors can be used again.
  if (mode_ == OperatingMode::MPC_STANCE && policy_fresh && IsTrotMode(policy.mode)) {
    const bool confirmed_start = gait_transition_ == GaitTransition::STARTING_TROT &&
        wants_trot && policy.sequence > gait_request_policy_sequence_;
    TransitionTo(OperatingMode::MPC_TROT, now_seconds);
    if (confirmed_start) {
      last_gait_confirmation_ros_s_ = now_seconds;
      gait_transition_ = GaitTransition::NONE;
      gait_condition_since_seconds_ = -1.0;
    } else {
      request_gait(false);
    }
    return;
  }
  if (gait_transition_ == GaitTransition::STARTING_TROT) {
    // 启动尚未确认时允许取消；确认后才进入正常 Trot 的停车流程。
    if (!wants_trot) {
      backend_->CancelPendingTrot();
      last_start_cancel_ros_s_ = now_seconds;
      limited_command_ = {};
      gait_transition_ = GaitTransition::NONE;
      gait_condition_since_seconds_ = -1.0;
    } else {
      backend_->RequestGait(true);
    }
    return;
  }

  if (gait_transition_ == GaitTransition::STOPPING_TROT) {
    // 等待新的四足站立策略，不在对角支撑阶段直接宣告停车完成。
    const bool stance_confirmed = policy_fresh &&
        policy.sequence > gait_request_policy_sequence_ &&
        policy.mode == kStanceMode && !IsTrotMode(policy.next_contact_mode);
    if (policy_fresh && !stance_confirmed && stop_contact_transfer_.output().active) {
      stop_contact_transfer_.Reset();
    }
    if (stance_confirmed) {
      if (stop_contact_transfer_enabled_ &&
          (stop_contact_transfer_.output().active || IsTrotMode(last_wbc_trot_diagonal_))) {
        if (!stop_contact_transfer_.output().active) {
          // Freeze the most recent corroborated local gradient for the
          // transfer. Never learn it from the feet currently being tested.
          if (const auto local = local_support_plane_.slope(
                  now_seconds, estimate_.position.x(), estimate_.position.y())) {
            qualified_ground_slope_ = local;
            stop_ground_xy_yaw_ << estimate_.position.head<2>(), estimate_.euler_zyx.x();
            stop_ground_stamp_s_ = now_seconds;
          }
          stop_contact_transfer_.Start(last_wbc_trot_diagonal_, qualified_ground_slope_, posture_recovery_);
        }
        const bool quiet_for_probe = estimate_.valid &&
            estimate_.velocity_world.head<2>().norm() <= 0.10 &&
            std::abs(estimate_.velocity_world.z()) <= 0.05 &&
            estimate_.angular_velocity_world.norm() <= 0.35 &&
            estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff() <= 0.30 &&
            consecutive_wbc_failures_ == 0;
        const bool attitude_ok = estimate_.valid && consecutive_wbc_failures_ == 0 &&
            estimate_.euler_zyx.allFinite() && estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff() <= .25 &&
            estimate_.angular_velocity_world.norm() <= .35;
        const bool rebalance = estimate_.valid && attitude_guard_.rebalanceTransfer(
            estimate_.euler_zyx.z(), estimate_.euler_zyx.y(), estimate_.angular_velocity_world.head<2>().norm());
        stop_contact_transfer_.Advance(estimate_.foot_vertical, dt, quiet_for_probe, attitude_ok, rebalance);
        // Keep WBC on the confirmed supports until the remaining feet qualify.
        if (!stop_contact_transfer_.output().complete) return;
      }
      if (stop_height_recovery_enabled_ && estimate_.valid) {
        const double height_m = estimate_.position.z();
        const double vertical_speed_mps = std::clamp(estimate_.velocity_world.z(),
            -kStopHeightMaxSpeedMps, kStopHeightMaxSpeedMps);
        stance_height_recovery_.StartAfterParking(height_m, vertical_speed_mps,
            stop_contact_transfer_.output().complete,
            motion_height_guard_.active() || motion_height_guard_.BelowRecoveryHeight(height_m) ||
            (reverse_motion_guard_.reverseInhibited() &&
             height_m < reverse_motion_guard_.recoveryThreshold().value_or(height_m)));
      }
      last_gait_confirmation_ros_s_ = now_seconds;
      gait_transition_ = GaitTransition::NONE;
      gait_condition_since_seconds_ = -1.0;
      TransitionTo(OperatingMode::MPC_STANCE, now_seconds);
    }
    return;
  }

  if (mode_ == OperatingMode::MPC_STANCE) {
    if (!wants_trot || !policy_fresh || motion_height_guard_.stopping() || !reverse_motion_guard_.AllowsOtherMotion()) {
      gait_condition_since_seconds_ = -1.0;
      return;
    }
    if (gait_condition_since_seconds_ < 0.0) {
      gait_condition_since_seconds_ = now_seconds;
    }
    if (now_seconds - gait_condition_since_seconds_ >= trot_entry_dwell_s_) {
      request_gait(true);
    }
    return;
  }

  if (reverse_motion_guard_.braking() || motion_height_guard_.stopping() || attitude_guard_.stopping()) {
    parking_steps_.Reset();
    // Switch to permanent stance at the next gait event after braking.
    // Skip the normal stick dwell once the governed target has reached zero.
    if (policy_fresh && command.vx == 0.0 && command.vy == 0.0 && command.yaw == 0.0) {
      request_gait(false);
    }
    return;
  }
  // A manual stance request brakes through SelectVelocityCommand too.
  // Do not count that moving swing as a step in place.
  const bool stop_requested = (!park_in_place_ && !trot_enabled_) ||
      (!step_in_place && IsBelowTrotExitThreshold(command, trot_command_thresholds_)) || !command.active;
  // A live input can cancel the neutral dwell before the asynchronous
  // STANCE request. Once sent, wait for safe support rather than racing it.
  const auto& submitted = last_submitted_velocity_;
  const bool resumed_before_request = trot_enabled_ && !motion_height_guard_.active() && !attitude_guard_.active() &&
      gait_condition_since_seconds_ >= 0.0 && policy_fresh && intent.active &&
      ExceedsTrotEntryThreshold(intent, trot_command_thresholds_) &&
      intent.vx * submitted.vx >= 0.0 && intent.vy * submitted.vy >= 0.0 &&
      intent.yaw * submitted.yaw >= 0.0 &&
      (!reverse_motion_guard_.reverseBlocked() || intent.vx >= 0.0 ||
       std::hypot(intent.vy, intent.yaw) > 0.0);
  if (!stop_requested || resumed_before_request) {
    parking_steps_.Reset();
    backend_->RequestGait(true);
    gait_condition_since_seconds_ = -1.0;
    return;
  }
  if (gait_condition_since_seconds_ < 0.0) {
    gait_condition_since_seconds_ = now_seconds;
  }
  const double elapsed = now_seconds - gait_condition_since_seconds_;
  const bool step_safe = park_in_place_ && !prone_return_.pending() &&
      policy_fresh && estimate_.valid && estimate_.foot_vertical.valid &&
      dt > 0. && dt <= .012 && !consecutive_wbc_failures_ &&
      !attitude_guard_.active() && !motion_height_guard_.active() &&
      estimate_.position.z() >= nominal_height_m_ - .030 &&
      estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff() < .140 &&
      estimate_.angular_velocity_world.head<2>().norm() < 1.6;
  if (!step_safe) {
    parking_steps_.Reset();
  } else if (submitted.vx == 0. && submitted.vy == 0. && submitted.yaw == 0.) {
    parking_steps_.Observe(policy.mode, last_wbc_trot_diagonal_);
  }
  // The stop dwell and the two lift-offs run concurrently. Bound the
  // optional stepping time even if a contact event is missing. This
  // deadline can only request stance, never qualify a supporting foot.
  const bool collect = step_safe && parking_steps_.count() < 2 &&
      elapsed < std::max(trot_exit_dwell_s_, 1.25 * parking_period_s_);
  if (elapsed >= trot_exit_dwell_s_ && !collect) request_gait(false);
}

// Real hardware only. A relaxed calf can settle slightly below its joint
// limit after the drives release. Never start full-gain PD from that sample.
bool NmpcWbcController::CheckStandEntry(double now_seconds) {
  const auto& limits = safety_monitor_->limits();
  const auto reject = [&](std::size_t index) {
    require_stand_release_ = true;
    RCLCPP_WARN(get_node()->get_logger(),
                "Stand blocked before enabling PD: check feedback/limits (joint=%zu), release STANCE",
                index);
    return false;
  };
  if (!communication_ok_ || physical_estop_ || reset_calibration_pending_ ||
      !calibrated_ || requires_recalibration_) return reject(kJointCount);
  std::optional<std::size_t> calf;
  for (std::size_t j = 0; j < kJointCount; ++j) {
    const double q = joints_state_.position[j];
    if (!(joints_state_.valid[j] >= .5) || !std::isfinite(q) ||
        !std::isfinite(joints_state_.velocity[j]) || !std::isfinite(joints_state_.effort[j]) ||
        !(joints_state_.temperature[j] <= limits.max_temperature_c) ||
        q > limits.upper_position[j] + limits.joint_position_tolerance_rad) return reject(j);
    if (q >= limits.lower_position[j] - limits.joint_position_tolerance_rad) continue;
    if (!completed_lie_down_ || calf || j % kJointsPerLeg != 2 ||
        q < limits.lower_position[j] - SafetyInput::kProneCalfMarginRad ||
        !prone_return_.NearTarget(joints_state_)) return reject(j);
    calf = j;
  }
  if (!calf) return true;
  recovering_calf_ = calf;
  calf_in_range_since_ = -1.;
  TransitionTo(OperatingMode::STAND_RECOVERY, now_seconds);
  RCLCPP_INFO(get_node()->get_logger(), "Hold STANCE for limited calf recovery: joint=%zu q=%.5f",
              *calf, joints_state_.position[*calf]);
  return false;  // Stay disabled until the first full safety check in this mode.
}

bool NmpcWbcController::RecoverProneCalf(
    double now_seconds, bool held, HybridJointCommand& command) {
  command = {};
  const double elapsed = now_seconds - state_entered_seconds_;
  if (!held || !recovering_calf_ || !completed_lie_down_ || !communication_ok_ ||
      !calibrated_ || requires_recalibration_ || reset_calibration_pending_ || physical_estop_ ||
      !prone_return_.NearTarget(joints_state_) || !(elapsed >= 0. && elapsed < .35)) {
    require_stand_release_ = true;
    RCLCPP_WARN(get_node()->get_logger(), "Calf recovery cancelled or timed out, release STANCE");
    TransitionTo(OperatingMode::PASSIVE, now_seconds);
    return false;
  }
  const auto j = *recovering_calf_;
  const double lower = safety_monitor_->limits().lower_position[j];
  const double q = joints_state_.position[j];
  if (q < lower + .001 || std::abs(joints_state_.velocity[j]) > .15) {
    calf_in_range_since_ = -1.;
  } else if (calf_in_range_since_ < 0.) {
    calf_in_range_since_ = now_seconds;
  } else if (now_seconds - calf_in_range_since_ >= .040) {
    // TransitionTo re-samples all twelve positions for the normal stand ramp.
    TransitionTo(OperatingMode::STAND_UP, now_seconds);
    // Keep the limited spring for this final sample instead of sending a
    // single disable packet between recovery and the normal stand ramp.
  }
  // No feedforward or motion on the other eleven joints. The bounded spring
  // targets 8 mrad inside the limit, ramping up over 80 ms (max initial P 1.2 Nm).
  const double scale = SmoothStep(elapsed / .080);
  command.position = joints_state_.position;
  command.position[j] = std::max(q, lower + .008);
  command.kp[j] = 60. * scale;
  command.kd[j] = .5 * scale;
  return true;
}

// command/wbc 由本周期选中的控制路径填写。false 表示无法生成有效输出；
// true 也可能处于被动、标定或故障模式，调用方仍须根据 mode_ 选择安全命令。
bool NmpcWbcController::ApplyStateMachine(
    double now_seconds, double dt, const JoyInput& joy,
    const PolicySample& policy, bool policy_available,
    HybridJointCommand& command, WbcOutput& wbc) {
  const bool joy_fresh = now_seconds >= joy.stamp_seconds &&
      now_seconds - joy.stamp_seconds <= joy_timeout_s_;
  const RequestedMode request = joy_fresh ? joy.requested_mode : RequestedMode::NONE;
  const bool passive_edge = request == RequestedMode::PASSIVE && !passive_button_held_;
  if (joy_fresh) {
    passive_button_held_ = request == RequestedMode::PASSIVE || request == RequestedMode::ESTOP;
    if (joy.calibration_button_valid && request != RequestedMode::STANCE) require_stand_release_ = false;
  }
  const bool startup_ready = !IsRealHardware() ||
      startup_alignment_status_ == 0.0 || startup_alignment_status_ == 5.0;
  const bool calibration_requested = startup_calibration_input_gate_.Allow(
      startup_ready, joy.calibration_pressed,
      !IsRealHardware() || startup_alignment_status_ == 0.0 ||
          (joy_fresh && joy.calibration_button_valid)) &&
      request == RequestedMode::CALIBRATE;

  if (request == RequestedMode::ESTOP) {
    if (mode_ != OperatingMode::FAULT && controller_fault_reason_.empty()) {
      controller_fault_reason_ = "Software emergency stop";
    }
    TransitionTo(OperatingMode::FAULT, now_seconds);
  }
  if (mode_ == OperatingMode::FAULT) {
    // 故障锁存只由明确的 PASSIVE 请求复位；真机下次启动还需重新完成标定。
    if (passive_edge && now_seconds > state_entered_seconds_) {
      safety_monitor_->Reset();
      reset_calibration_pending_ = IsRealHardware();
      requires_recalibration_ = true;
      TransitionTo(OperatingMode::PASSIVE, now_seconds);
    }
    return true;
  }

  if (mode_ == OperatingMode::STAND_RECOVERY) {
    // A single stale STANCE message must not authorize an entire recovery.
    const bool held = request == RequestedMode::STANCE && joy.calibration_button_valid &&
        now_seconds - joy.stamp_seconds <= .10;
    return RecoverProneCalf(now_seconds, held, command);
  }

  if (IsRealHardware() && mode_ == OperatingMode::CALIBRATION && calibrated_ &&
      communication_ok_ && !reset_calibration_pending_) {
    // IOSDK recomputes this exact sample with the newly captured offsets.
    // It also reflects non-default calibration angles passed to the driver.
    prone_return_.Capture(joints_state_, safety_monitor_->limits());
  }
  if (mode_ == OperatingMode::LIE_DOWN) {
    const auto result = calibrated_ && !requires_recalibration_ && !reset_calibration_pending_
        ? prone_return_.Advance(joints_state_, dt, lie_down_duration_s_,
                                lie_down_kp_, lie_down_kd_, command)
        : ProneReturn::Result::Blocked;
    if (result == ProneReturn::Result::Blocked) {
      controller_fault_reason_ = "Lie-down blocked, invalid feedback or target not reached";
      RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
      TransitionTo(OperatingMode::FAULT, now_seconds);
      return false;
    }
    if (result == ProneReturn::Result::Complete) {
      completed_lie_down_ = true;
      require_stand_release_ = true;
      TransitionTo(OperatingMode::PASSIVE, now_seconds);
    }
    return true;
  }
  const bool manual_return = IsRealHardware() &&
      (mode_ == OperatingMode::STAND_UP || mode_ == OperatingMode::MPC_STANCE ||
       mode_ == OperatingMode::MPC_TROT);
  if (manual_return && passive_edge && calibrated_ && !requires_recalibration_ &&
      !reset_calibration_pending_ && prone_return_.hasTarget()) {
    prone_return_.Request(now_seconds);
    trot_enabled_ = false;
    RCLCPP_INFO(get_node()->get_logger(), "Manual lie-down requested");
  } else if (request == RequestedMode::PASSIVE && (!manual_return || !prone_return_.hasTarget())) {
    if (IsRealHardware() && startup_alignment_status_ >= 1.0 &&
        startup_alignment_status_ <= 4.0) {
      // LT+B also cancels the one-shot startup assist; no automatic retry.
      reset_calibration_pending_ = true;
    }
    TransitionTo(OperatingMode::PASSIVE, now_seconds);
  }
  if (prone_return_.pending() && (!joy_fresh || prone_return_.Expired(now_seconds))) {
    // Never execute a delayed fold after a failed parking attempt or input loss.
    prone_return_.Cancel();
    RCLCPP_WARN(get_node()->get_logger(), "Lie-down cancelled: joystick stale or parking not settled");
  }
  if (mode_ == OperatingMode::PASSIVE) {
    const bool explicit_start_flow = IsRealHardware() || legacy_joy_layout_;
    if (explicit_start_flow && calibration_requested &&
        (requires_recalibration_ || !calibrated_)) {
      TransitionTo(OperatingMode::CALIBRATION, now_seconds);
    } else if (estimate_.valid && backend_->solverHealthy() &&
               ((!explicit_start_flow &&
                 (request == RequestedMode::CALIBRATE ||
                  request == RequestedMode::STANCE || request == RequestedMode::TROT)) ||
                (explicit_start_flow && calibrated_ && !requires_recalibration_ && !require_stand_release_ &&
                 request == RequestedMode::STANCE))) {
      if (IsRealHardware() && !CheckStandEntry(now_seconds)) return false;
      TransitionTo(OperatingMode::STAND_UP, now_seconds);
    }
  }

  if (mode_ == OperatingMode::CALIBRATION) {
    if (calibrated_ && estimate_.valid) {
      requires_recalibration_ = false;
      TransitionTo(OperatingMode::PASSIVE, now_seconds);
    }
    return true;
  }

  if (mode_ == OperatingMode::PASSIVE) {
    return true;
  }

  if (mode_ == OperatingMode::STAND_UP) {
    const double elapsed = now_seconds - state_entered_seconds_;
    const double duration = std::max(0.1, stand_up_duration_s_);
    // 从进入起身时的实测关节角插值到固定站姿；随后单独平滑切换到稳定站立增益。
    // 目标速度为零，由位置误差与阻尼共同完成起身，不叠加 WBC 前馈力矩。
    const double phase = SmoothStep(elapsed / duration);
    const double settle_phase = SmoothStep(
        (elapsed - stand_up_duration_s_) /
        std::max(0.1, stand_up_settle_duration_s_));
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const std::size_t joint_in_leg = i % kJointsPerLeg;
      command.position[i] =
          (1.0 - phase) * stand_start_positions_[i] +
          phase * stand_up_joint_positions_[i];
      command.velocity[i] = 0.0;
      command.effort[i] = 0.0;
      const double initial_kp =
          joint_in_leg == 0
              ? stand_up_hip_kp_
              : (joint_in_leg == 1 ? stand_up_leg_kp_ : stand_up_calf_kp_);
      const double settled_kp =
          joint_in_leg == 0
              ? stand_up_settle_hip_kp_
              : (joint_in_leg == 1 ? stand_up_settle_leg_kp_
                                   : stand_up_settle_calf_kp_);
      command.kp[i] = initial_kp + settle_phase * (settled_kp - initial_kp);
      command.kd[i] = stand_up_kd_ + settle_phase * (stand_up_settle_kd_ - stand_up_kd_);
    }
    if (prone_return_.pending()) {
      prone_return_.Begin(joints_state_, command);
      TransitionTo(OperatingMode::LIE_DOWN, now_seconds);
      return true;
    }
    // 时间到达只是必要条件；关节位置/速度、基座速度及策略可用性同时满足才交接。
    bool joints_settled = true;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      joints_settled =
          joints_settled &&
          std::abs(joints_state_.position[i] - stand_up_joint_positions_[i]) <=
              stand_up_position_tolerance_rad_ &&
          std::abs(joints_state_.velocity[i]) <=
              stand_up_velocity_tolerance_rad_s_;
    }
    const bool ready = elapsed >= duration + stand_up_settle_duration_s_ &&
        joints_settled && estimate_.valid && policy_available && policy.mode == kStanceMode &&
        estimate_.velocity_world.norm() <=
            stand_up_base_velocity_tolerance_m_s_;
    if (!ready) {
      stand_up_ready_since_s_ = -1.0;
    } else if (stand_up_ready_since_s_ < 0.0) {
      stand_up_ready_since_s_ = now_seconds;
    }
    if (ready && now_seconds - stand_up_ready_since_s_ >= stand_up_ready_dwell_s_) {
      if (host_total_torque_command_) {
        // Sample the actual last stand command exactly once. A live stand
        // PD here would become a delayed high-gain feedback loop after the
        // actuator gains are zeroed by host-total mode.
        host_stance_handoff_start_valid_ = false;
        if (!BoundedHostTotalTorqueCommand(command, joints_state_,
                safety_monitor_->limits().effort_limit, host_stance_handoff_start_)) {
          controller_fault_reason_ = "Invalid host stance handoff sample";
          RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
          TransitionTo(OperatingMode::FAULT, now_seconds);
          return false;
        }
        host_stance_handoff_start_valid_ = true;
        command = host_stance_handoff_start_;
      }
      TransitionTo(OperatingMode::MPC_STANCE, now_seconds);
    } else if (stand_up_timeout_s_ > 0.0 && elapsed >= stand_up_timeout_s_) {
      controller_fault_reason_ = "Stand-up timed out before stable MPC handoff";
      RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
      TransitionTo(OperatingMode::FAULT, now_seconds);
      return false;
    }
    return true;
  }

  // A stop can be accepted only a few ticks before the diagonal changes.
  // Use the final swing while the neutral dwell is still pending if it will
  // expire before landing, or if sag recovery has already braked to rest.
  const bool pending_stop = gait_transition_ == GaitTransition::NONE &&
      (!parking_steps_.active() || parking_steps_.count() >= 2) &&
      gait_condition_since_seconds_ >= 0. &&
      (now_seconds - gait_condition_since_seconds_ + policy.time_to_contact_change_s >= trot_exit_dwell_s_ ||
       (motion_height_guard_.active() && IsBelowTrotExitThreshold(
           last_submitted_velocity_, trot_command_thresholds_)));
  // A renewed command can cancel the dwell. Finish only the landing already
  // in progress to avoid stepping the joint target back up mid-swing.
  const bool braking_to_stop = reverse_motion_guard_.braking() || motion_height_guard_.stopping() ||
      attitude_guard_.stopping();
  const double remaining = policy.time_to_contact_change_s;
  const auto brake = RecoveryBrakingRates();
  const bool braking_lands_this_step = braking_to_stop && remaining >= 0. &&
      std::max(std::abs(recovery_velocity_.vx), std::abs(recovery_velocity_.vy)) <= brake.xy * remaining &&
      std::abs(recovery_velocity_.yaw) <= brake.yaw * remaining;
  const bool finishing_swing = IsTrotMode(policy.mode) &&
      stop_contact_transfer_.output().descent.mode == policy.mode;
  stop_contact_transfer_.PrepareLanding(
      posture_recovery_ && stop_contact_transfer_enabled_ && policy_available && estimate_.valid &&
      mode_ == OperatingMode::MPC_TROT &&
      (gait_transition_ == GaitTransition::STOPPING_TROT || pending_stop ||
       braking_lands_this_step || finishing_swing), policy, dt,
      parking_steps_.nominal(policy.mode));
  if (!policy_available || measured_rbd_state_.size() == 0) {
    return false;
  }
  const bool stable_stance = mode_ == OperatingMode::MPC_STANCE &&
      gait_transition_ == GaitTransition::NONE && policy.mode == kStanceMode &&
      !IsTrotMode(policy.next_contact_mode);
  if (reverse_motion_guard_.reverseInhibited() || reverse_motion_guard_.restricted()) {
    stance_height_recovery_.ObserveReverseSag(stable_stance && estimate_.valid,
        estimate_.position.z() < reverse_motion_guard_.recoveryThreshold().value_or(0.));
  }
  stance_height_recovery_.ObserveParkedTilt(stable_stance && estimate_.valid,
      estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff(), dt);
  auto recovery = mode_ == OperatingMode::MPC_STANCE && policy.mode == kStanceMode &&
          stance_height_recovery_.active()
      ? stance_height_recovery_.Advance(dt, nominal_height_m_, kStopHeightMaxSpeedMps,
                                        kStopHeightMaxAccelerationMps2)
      : std::nullopt;
  if (mode_ == OperatingMode::MPC_TROT && motion_height_guard_.active() &&
      motion_height_guard_.referenceHeight()) {
    recovery = motion_height_recovery_.Advance(
        dt, *motion_height_guard_.referenceHeight(), kStopHeightMaxSpeedMps, kStopHeightMaxAccelerationMps2);
    if (recovery) recovery->extra_acceleration_limit_mps2 = TrotHeightReference::kMaxExtraAcceleration;
  }
  if (mode_ == OperatingMode::MPC_TROT && anticipate_trot_height_) {
    const bool unloading = policy.mode == kStanceMode && IsTrotMode(policy.next_contact_mode);
    auto early = trot_height_reference_.Update(
        motion_height_guard_.referenceHeight(), nominal_height_m_, estimate_.position.z(),
        estimate_.velocity_world.z(), unloading ? std::optional<double>(policy.time_to_contact_change_s) : std::nullopt,
        gait_transition_ == GaitTransition::NONE, motion_height_guard_.active(), dt);
    if (early) recovery = early;
  }
  if (recovery && recovery->parked_four_support) {
    recovery->parked_recovery_trial = parked_recovery_trial_;
    const auto& evidence = estimator_->contactEvidence();
    recovery->allow_tracking_replan = evidence.valid &&
        std::all_of(evidence.state.begin(), evidence.state.end(), [](int state) {
          return state == FootContactObserver::Consistent || state == FootContactObserver::WeakSupportCandidate;
        });
    recovery->weak_front_leg = stance_support_guard_.weakFrontLeg();
    recovery->weak_front_support = stance_support_guard_.recovering() &&
        stance_support_guard_.frontRatio() >= .05 && stance_support_guard_.frontRatio() < .25;
  }
  if (recovery && recovery->anchor_confirmed_support) {
    recovery->recenter = stance_recenter_;
    recovery->nominal_support_offset_m = nominal_support_offset_m_;
  }
  wbc = backend_->ComputeWbc(policy, measured_rbd_state_, dt, stable_stance,
                             stop_contact_transfer_.output(), recovery,
                             stable_stance ? stance_fore_aft_hold_.acceleration() : 0.);
  if (posture_recovery_ && stop_contact_transfer_.output().active) {
    std::array<double, kLegCount> tracking_error{};
    std::array<bool, kLegCount> quiet_residual{}, corroborated{};
    const auto& report = estimator_->contactEvidence();
    if (wbc.valid) {
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const auto i = leg * kJointsPerLeg;
        quiet_residual[leg] = report.valid && std::abs(report.xy_mps[leg]) <= .060 &&
            std::isfinite(report.calf_residual_nm[leg]) && std::abs(report.calf_residual_nm[leg]) > 3.;
        // Only independent, stationary peers may corroborate the extended
        // plane check. A positive calf residual is a witness, not a force.
        corroborated[leg] = quiet_residual[leg] && report.calf_residual_nm[leg] >= 4.5 &&
            std::abs(report.vz_mps[leg]) <= .05 && std::abs(report.gap_m[leg]) <= .025 &&
            (report.state[leg] == FootContactObserver::LandingPending ||
             report.state[leg] == FootContactObserver::Consistent);
        for (std::size_t peer = 0; peer < kLegCount && corroborated[leg]; ++peer) {
          if (peer != leg) corroborated[leg] = LocalSupportPlane::Loaded(report, peer,
              estimator_->plannedContactTrust()[peer], wbc.qp_fz_n[peer]);
        }
        tracking_error[leg] = std::max(std::abs(wbc.command.position[i + 1] - joints_state_.position[i + 1]),
                                       std::abs(wbc.command.position[i + 2] - joints_state_.position[i + 2]));
      }
    }
    stop_contact_transfer_.ObserveSolution(wbc.valid, wbc.qp_fz_n, backend_->modelInfo().robotMass * 9.81,
                                           dt, tracking_error, quiet_residual, corroborated);
  }
  if (!wbc.valid) {
    prone_return_.Ready(false, dt);
    ++consecutive_wbc_failures_;
    if (consecutive_wbc_failures_ >= max_consecutive_wbc_failures_) {
      controller_fault_reason_ = "WBC consecutive failures";
      RCLCPP_ERROR(
          get_node()->get_logger(),
          "WBC failed for %d consecutive control cycles; entering FAULT",
          consecutive_wbc_failures_);
      TransitionTo(OperatingMode::FAULT, now_seconds);
      return false;
    }

    // 未达到连续失败阈值时短暂退回固定站姿 PD，避免单次 QP 失败立即失去支撑。
    // 这是命令回退，不清除失败计数；达到阈值仍进入 FAULT。
    if (host_total_torque_command_) {
      // Hold the most recently sent bounded total, not a newly sampled
      // high-gain stand PD. The original consecutive-failure limit above
      // still faults after the same number of failed WBC cycles.
      command = {};
      command.position = joints_state_.position;
      if (host_total_torque_budget_.active) {
        command.effort = host_total_torque_budget_.sent_total_nm;
      } else if (host_stance_handoff_start_valid_) {
        command = host_stance_handoff_start_;
      }
      // No valid previous output or handoff latch: fail closed to zero.
    } else {
      command = PositionPdCommand(
          stand_up_joint_positions_,
          {stand_up_settle_hip_kp_, stand_up_settle_leg_kp_,
           stand_up_settle_calf_kp_},
          stand_up_settle_kd_);
    }
    return true;
  }
  consecutive_wbc_failures_ = 0;
  if (mode_ == OperatingMode::MPC_TROT && IsTrotMode(wbc.support_mode)) {
    last_wbc_trot_diagonal_ = wbc.support_mode;
  }
  command = wbc.command;
  // The backend uses the same final PD gains/targets to reserve torque before
  // solving. Preserve those gains after the QP's budget check.
  if (mode_ == OperatingMode::MPC_STANCE && stance_handoff_active_) {
    // 仅插值目标和增益会产生力矩交叉项；BlendHybridCommands 用前馈补偿保持总力矩连续。
    const double alpha = SmoothStep(
        (now_seconds - state_entered_seconds_) /
        std::max(0.1, handoff_duration_s_));
    if (host_total_torque_command_) {
      if (!host_stance_handoff_start_valid_) {
        controller_fault_reason_ = "Missing host stance handoff effort latch";
        RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
        TransitionTo(OperatingMode::FAULT, now_seconds);
        return false;
      }
      // BlendHybridCommands preserves the current-sample total identity:
      // (1-alpha)*fixed_start + alpha*(WBC_FF + same-sample_PD). The
      // fixed start has zero gains, so it cannot acquire delayed stand PD.
      // The common final host boundary still validates and caps this total.
      command = BlendHybridCommands(
          host_stance_handoff_start_, command, joints_state_, alpha);
    } else {
      const auto stand_command = PositionPdCommand(
          stand_up_joint_positions_,
          {stand_up_settle_hip_kp_, stand_up_settle_leg_kp_,
           stand_up_settle_calf_kp_},
          stand_up_settle_kd_);
      command = BlendHybridCommands(stand_command, command, joints_state_, alpha);
    }
  }
  if (prone_return_.pending()) {
    const bool quiet = stable_stance && wbc.support_mode == kStanceMode &&
        calibrated_ && !requires_recalibration_ && estimate_.valid &&
        estimate_.velocity_world.norm() < .10 && estimate_.angular_velocity_world.norm() < .35 &&
        estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff() < .18 &&
        ProneReturn::Supporting(wbc.qp_fz_n, backend_->modelInfo().robotMass * 9.81);
    if (prone_return_.Ready(quiet, dt)) {
      prone_return_.Begin(joints_state_, command);
      TransitionTo(OperatingMode::LIE_DOWN, now_seconds);
    }
  }
  return true;
}

}  // namespace custom_dog_control
