#include "custom_dog_control/controller/NmpcWbcController.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <pluginlib/class_list_macros.hpp>

#include "custom_dog_control/control/ImuFreshness.hpp"

namespace custom_dog_control {

// Use the same slew for the commanded velocity and the forecast of
// whether this swing is the final one before a protective stop.
NmpcWbcController::BrakingRates NmpcWbcController::RecoveryBrakingRates() const {
  return {std::max({velocity_limits_.acceleration_xy, joystick_deceleration_xy_,
                    velocity_limits_.acceleration_x_reverse.value_or(0.0),
                    attitude_guard_.active() ? 1.0 : 0.0}),
          std::max({velocity_limits_.acceleration_yaw, joystick_deceleration_yaw_,
                    attitude_guard_.active() ? 2.5 : 0.0})};
}

controller_interface::return_type NmpcWbcController::update(
    const rclcpp::Time& time, const rclcpp::Duration& period) {
  // 估计、限速及 WBC 使用有界步长；诊断仍记录真实周期，以免掩盖调度抖动或超时。
  const auto trace_start_ns = cycle_trace_ && cycle_trace_->enabled()
      ? diagnostics::TraceSteadyNs() : 0;
  const double dt = std::clamp(period.seconds(), 1e-4, 0.02);
  control_period_ms_ = period.seconds() * 1000.0;
  control_timing_.Add(control_period_ms_);
  ReadHardwareState();
  if (IsRealHardware()) {
    io_timing_.Add(io_period_ms_);
  }
  // 回调只更新输入缓冲；本周期读取快照后统一仲裁速度、推进状态和写入硬件。
  imu_sample_ = *imu_buffer_.readFromRT();
  const JoyInput joy = *joy_buffer_.readFromRT();
  const VelocityCommand cmd_vel = *cmd_vel_buffer_.readFromRT();
  // A real IMU callback can arrive after the manager captured this cycle's
  // time. Read the same ROS clock only AFTER copying the input snapshot;
  // otherwise a newly received sample can be mistaken for a future sample.
  // Simulation retains the physics update timestamp and its clock domain.
  const rclcpp::Time state_time =
      IsRealHardware() ? get_node()->get_clock()->now() : time;
  const double now_seconds = state_time.seconds();
  joints_state_.stamp_valid = !IsRealHardware();
  if (joints_state_.stamp_valid) joints_state_.stamp_seconds = now_seconds;
  joy_callback_to_update_s_ = joy.stamp_seconds > 0.0 && now_seconds >= joy.stamp_seconds
      ? now_seconds - joy.stamp_seconds : std::numeric_limits<double>::quiet_NaN();
  joy_publish_to_callback_s_ =
      joy.source_stamp_seconds > 0.0 && joy.stamp_seconds >= joy.source_stamp_seconds
          ? joy.stamp_seconds - joy.source_stamp_seconds : std::numeric_limits<double>::quiet_NaN();
  const VelocityCommand command = SelectVelocityCommand(joy, cmd_vel, now_seconds, dt);
  VelocityCommand gait_command = command;

  const bool estimation_ready = !IsRealHardware() ||
      (calibrated_ && !reset_calibration_pending_ &&
       mode_ != OperatingMode::FAULT &&
       (!requires_recalibration_ || mode_ == OperatingMode::CALIBRATION));
  if (calibration_gate_.Update(estimation_ready)) {
    simulation_effort_delay_.Reset();
    estimator_->Reset(nominal_height_m_);
    backend_->InvalidateObservation();
    estimate_ = EstimatedState{};
    last_policy_ = PolicySample{};
    policy_buffer_.writeFromNonRT(PolicySample{});
    measured_rbd_state_.resize(0);
    last_target_update_seconds_ = -1.0;
    last_submitted_velocity_ = {};
    target_command_was_moving_ = false;
    reverse_motion_guard_.Reset();
    motion_height_guard_.Reset();
    attitude_guard_.Reset();
    motion_height_recovery_.Reset();
    recovery_velocity_ = {};
  }

  // 估计器先使用上一份有效策略的接触计划；首次获得策略前按四足支撑初始化。
  // planned contacts 是模型假设，不能当作真实足端触地测量。
  const auto& stop_contact = stop_contact_transfer_.output();
  const std::size_t planned_mode = stop_contact.active ? stop_contact.contactMode()
      : (last_policy_.valid ? last_policy_.mode : kStanceMode);
  const auto contacts = ContactFlags(planned_mode);
  const auto* transfer_trust = stop_contact.active ? &stop_contact.load_fraction : nullptr;
  const auto imu_freshness = EvaluateImuFreshness(
      imu_sample_, now_seconds, safety_monitor_->limits().imu_timeout_s);
  const bool imu_fresh = imu_freshness == ImuFreshnessStatus::Fresh;
  imu_orientation_prediction_s_ = 0.0;
  const char* estimate_invalid_reason = "kinematic estimator returned invalid state";
  if (!estimation_ready || !imu_fresh) attitude_innovation_.Reset();
  const auto estimator_imu = estimation_ready && imu_fresh && attitude_rate_rad_s_ > 0.
      ? attitude_innovation_.Apply(imu_sample_, attitude_rate_rad_s_) : imu_sample_;
  if (!estimation_ready) {
    estimate_invalid_reason = "calibration/operating-mode gate is closed";
    estimate_ = EstimatedState{};
  } else if (IsRealHardware() && !communication_ok_) {
    estimate_invalid_reason = "motor communication is invalid";
    estimate_ = EstimatedState{};
  } else if (IsRealHardware() && !imu_fresh) {
    estimate_invalid_reason = ImuFreshnessReason(imu_freshness);
    estimate_ = EstimatedState{};
  } else if (!IsRealHardware() && use_sim_ground_truth_) {
    estimate_invalid_reason = "simulation ground truth is invalid or stale";
    estimate_ = *ground_truth_buffer_.readFromRT();
    estimate_.valid =
        estimate_.valid &&
        now_seconds - estimate_.stamp_seconds <= ground_truth_timeout_s_;
    if (estimate_.valid && (stop_contact_transfer_enabled_ || posture_recovery_ || stance_recenter_) && imu_fresh) {
      estimate_.foot_vertical = estimator_->Update(joints_state_, imu_sample_, contacts, dt,
                                                    0.0, transfer_trust).foot_vertical;
    }
  } else {
    // Predict only a fresh attitude's known host age, never an assumed device
    // delay. Keep the original IMU timestamp for freshness and diagnostics.
    if (imu_fresh) {
      imu_orientation_prediction_s_ = std::min(
          now_seconds - imu_sample_.stamp_seconds, imu_orientation_prediction_max_s_);
    }
    estimate_ = estimator_->Update(joints_state_, estimator_imu, contacts, dt,
                                   imu_orientation_prediction_s_, transfer_trust);
  }
  if (!estimate_.valid) estimator_->InvalidateContactEvidence();
  // 无效估计不推进优化器观测/目标；后面的安全检查和状态机仍会执行。
  if (estimate_.valid) {
    const bool walking = mode_ == OperatingMode::MPC_TROT && gait_transition_ == GaitTransition::NONE;
    if (walking || posture_recovery_ || stance_recenter_) {
      estimator_->PopulateSupportGeometry(estimate_.foot_vertical);
    }
    const bool quiet_stance = mode_ == OperatingMode::MPC_STANCE &&
        gait_transition_ == GaitTransition::NONE && last_policy_.valid &&
        last_policy_.mode == kStanceMode && !IsTrotMode(last_policy_.next_contact_mode) &&
        estimate_.velocity_world.norm() < 0.05 &&
        estimate_.angular_velocity_world.norm() < 0.35 &&
        estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff() < 0.20;
    if (mode_ == OperatingMode::MPC_STANCE) {
      const bool ready_for_recovery = !posture_recovery_ || !motion_height_guard_.stopping() ||
          (stance_support_guard_.ready() && estimate_.foot_vertical.valid &&
           StanceSupportGuard::GeometrySafe(estimate_.euler_zyx.y(), estimate_.foot_vertical.rear_knee_clearance_m));
      motion_height_guard_.ObserveStance(estimate_.position.z(), quiet_stance && ready_for_recovery,
                                         dt, nominal_height_m_);
    }
    {
      const bool limited = motion_height_guard_.turnLimited();
      motion_height_guard_.ObserveTurn(last_submitted_velocity_.yaw, estimate_.position.z(),
          estimate_.euler_zyx.z(), estimate_.foot_vertical.rear_knee_clearance_m, walking, dt, nominal_height_m_);
      if (motion_height_guard_.turnLimited() && !limited) {
        RCLCPP_INFO(get_node()->get_logger(), "Turn slowdown at z=%.3f m, roll=%.3f rad, estimated knee clearance=%.3f m",
                    estimate_.position.z(), estimate_.euler_zyx.z(), estimate_.foot_vertical.rear_knee_clearance_m);
      }
    }
    const bool was_reverse_braking = reverse_motion_guard_.braking();
    const bool was_height_limited = motion_height_guard_.active();
    const bool was_limited = was_reverse_braking || was_height_limited || attitude_guard_.active();
    const bool was_attitude_stop = attitude_guard_.stopping();
    attitude_guard_.Update(estimate_.euler_zyx.z(), estimate_.euler_zyx.y(),
        estimate_.angular_velocity_world.head<2>().norm(),
        walking || gait_transition_ == GaitTransition::STOPPING_TROT,
        quiet_stance && (!posture_recovery_ || stance_support_guard_.ready()), dt);
    if (attitude_guard_.stopping() && !was_attitude_stop) {
      RCLCPP_INFO(get_node()->get_logger(), "Attitude braking, roll=%.3f pitch=%.3f rate=%.3f",
                  estimate_.euler_zyx.z(), estimate_.euler_zyx.y(),
                  estimate_.angular_velocity_world.head<2>().norm());
    }
    reverse_motion_guard_.Update(estimate_.position.z(), walking, selected_velocity_intent_.vx,
                                 last_submitted_velocity_.vx, rear_calf_torque_request_ratio_, dt);
    motion_height_guard_.Update(estimate_.position.z(), walking, dt);
    if (motion_height_guard_.active() && !was_height_limited) {
      motion_height_recovery_.Start(estimate_.position.z(),
                                    std::clamp(estimate_.velocity_world.z(), -0.08, 0.08));
      RCLCPP_INFO(get_node()->get_logger(), "Motion height recovery at %.3f m", estimate_.position.z());
    }
    if (reverse_motion_guard_.braking() && !was_reverse_braking) {
      reverse_block_start_ = now_seconds;
      if (guarded_rearm_) {
        reverse_motion_guard_.RequireNeutral();
        reverse_from_joy_ = velocity_command_selector_.last_source_was_joystick();
      }
        RCLCPP_INFO(get_node()->get_logger(),
                    "Reverse recovery braking at height %.3f m, rear calf torque ratio %.3f",
                    estimate_.position.z(), rear_calf_torque_request_ratio_);
    }
    if (reverse_motion_guard_.braking() || motion_height_guard_.active() || attitude_guard_.active()) {
      if (!was_limited) recovery_velocity_ = last_submitted_velocity_;
      const bool stopping = reverse_motion_guard_.braking() || motion_height_guard_.stopping() ||
          attitude_guard_.stopping();
      const bool restore = walking && !stopping && !motion_height_guard_.active();
      const auto slow = [&](double previous, double requested, double live, double accel, double brake, double cap) {
        return attitude_guard_.LimitedAxis(previous, stopping ? 0. : requested, accel, brake, cap, dt,
                                            restore && live * requested > 0.);
      };
      const auto [brake_xy, brake_yaw] = RecoveryBrakingRates();
      const auto& live = selected_velocity_intent_;
      const double ax = command.vx < 0. ? velocity_limits_.acceleration_x_reverse.value_or(
          velocity_limits_.acceleration_xy) : velocity_limits_.acceleration_xy;
      recovery_velocity_.vx = slow(recovery_velocity_.vx, command.vx, live.vx, ax, brake_xy,
                                    command.vx < 0. ? .20 : .60);
      recovery_velocity_.vy = slow(recovery_velocity_.vy, command.vy, live.vy,
                                    velocity_limits_.acceleration_xy, brake_xy, .25);
      recovery_velocity_.yaw = slow(recovery_velocity_.yaw, command.yaw, live.yaw,
                                     velocity_limits_.acceleration_yaw, brake_yaw, .90);
      gait_command = recovery_velocity_;
    } else if (was_limited) {
      motion_height_recovery_.Reset();
      limited_command_ = gait_command = recovery_velocity_;
    }
    if (motion_height_guard_.turnLimited()) {
      gait_command.yaw = motion_height_guard_.LimitTurn(gait_command.yaw,
          std::max(velocity_limits_.acceleration_yaw, joystick_deceleration_yaw_), dt);
      limited_command_.yaw = gait_command.yaw;
      if (motion_height_guard_.active() || reverse_motion_guard_.braking() || attitude_guard_.active())
        recovery_velocity_.yaw = gait_command.yaw;
    }
    observation_time_ += dt;
    measured_rbd_state_ = backend_->UpdateObservation(
        estimate_, joints_state_, observation_time_, planned_mode);
    // 原始速度请求仍交给步态监督器；在新 Trot 策略确认前，给后端的速度参考保持零。
    // 否则求解器仍按四足站立约束工作时，运动目标已经向前推进，会积累跟踪误差。
    VelocityCommand backend_command = gait_command;
    // During the neutral dwell send an exact zero, including a small
    // residual stick offset. A fresh movement request cancels the dwell.
    const bool parking_zero = park_in_place_ && gait_transition_ == GaitTransition::NONE &&
        IsBelowTrotExitThreshold(gait_command, trot_command_thresholds_) &&
        (!trot_enabled_ || !selected_velocity_intent_.active ||
         !ExceedsTrotEntryThreshold(selected_velocity_intent_, trot_command_thresholds_));
    if (mode_ != OperatingMode::MPC_TROT || parking_zero ||
        (stop_contact_transfer_enabled_ && gait_transition_ == GaitTransition::STOPPING_TROT)) {
      backend_command.vx = 0.0;
      backend_command.vy = 0.0;
      backend_command.yaw = 0.0;
    } else {
      // 只按偏航角把世界系水平速度投影到机体前向/侧向，与速度指令使用同一平面基准。
      // 这里不是包含 roll/pitch 的完整三维坐标变换。
      const double yaw = estimate_.euler_zyx.x();
      const double cos_yaw = std::cos(yaw);
      const double sin_yaw = std::sin(yaw);
      const double measured_vx_body =
          cos_yaw * estimate_.velocity_world.x() +
          sin_yaw * estimate_.velocity_world.y();
      const double measured_vy_body =
          -sin_yaw * estimate_.velocity_world.x() +
          cos_yaw * estimate_.velocity_world.y();
      const bool forward_stick = velocity_command_selector_.last_source_was_joystick() &&
          selected_velocity_intent_.vx > 0.0 && !reverse_motion_guard_.braking() &&
          !motion_height_guard_.active() && !was_limited && attitude_guard_.allowForwardFloor();
      backend_command.vx = LimitAcceleratingReference(
          gait_command.vx, measured_vx_body, max_reference_lead_xy_m_s_,
          forward_stick ? joystick_min_forward_m_s_ : 0.0);
      backend_command.vy = LimitAcceleratingReference(
          gait_command.vy, measured_vy_body, max_reference_lead_xy_m_s_);
      backend_command.yaw = LimitAcceleratingReference(
          gait_command.yaw, estimate_.angular_velocity_world.z(),
          max_reference_lead_yaw_rad_s_);
    }
    governed_command_ = backend_command;
    const bool target_command_is_moving =
        std::max({std::abs(backend_command.vx),
                  std::abs(backend_command.vy),
                  std::abs(backend_command.yaw)}) > 1e-3;
    // Keep ordinary target updates at 50 ms. During a release or
    // supervised brake refresh at the solver cadence instead.
    const bool releasing = velocity_command_selector_.last_source_was_joystick() &&
        ((selected_velocity_intent_.vx == 0. && last_submitted_velocity_.vx != 0.) ||
         (selected_velocity_intent_.vy == 0. && last_submitted_velocity_.vy != 0.) ||
         (selected_velocity_intent_.yaw == 0. && last_submitted_velocity_.yaw != 0.));
    const bool braking = releasing || attitude_guard_.active() ||
        motion_height_guard_.active() || reverse_motion_guard_.braking();
    const bool moving_target_update_due = target_command_is_moving &&
        now_seconds - last_target_update_seconds_ >= (braking ? .020 : .050);
    const double stance_anchor_error = std::hypot(
        estimate_.position.x() - stance_anchor_xy_[0],
        estimate_.position.y() - stance_anchor_xy_[1]);
    const bool stance_reanchor_due =
        mode_ == OperatingMode::MPC_STANCE && !target_command_is_moving &&
        stance_anchor_error >= stance_reanchor_distance_m_;
    // 两次更新之间保持参考不变，避免位置控制向 WBC 交接期间不断扰动求解目标。
    if (last_target_update_seconds_ < 0.0 || moving_target_update_due ||
        stance_reanchor_due ||
        (target_command_was_moving_ && !target_command_is_moving)) {
      if (!target_command_is_moving && velocity_command_selector_.last_source_was_joystick()) {
        if (joystick_deceleration_xy_ > 0.0) backend_command.vx = backend_command.vy = 0.0;
        if (joystick_deceleration_yaw_ > 0.0) backend_command.yaw = 0.0;
      }
      backend_->SetVelocityCommand(
          backend_command,
          stance_reanchor_due ||
              (target_command_was_moving_ && !target_command_is_moving));
      last_submitted_velocity_ = backend_command;
      last_target_update_seconds_ = now_seconds;
      if (!target_command_is_moving) {
        stance_anchor_xy_ = {estimate_.position.x(), estimate_.position.y()};
      }
    }
    target_command_was_moving_ = target_command_is_moving;
  }

  // 只有评估成功才替换策略缓存；序号变化才计入一次 MPC 求解耗时，
  // 因为同一份后台策略会被高频控制循环重复评估。
  PolicySample evaluated_policy;
  const bool evaluated = estimate_.valid &&
                         backend_->EvaluatePolicy(now_seconds, evaluated_policy);
  if (evaluated) {
    policy_buffer_.writeFromNonRT(evaluated_policy);
    if (evaluated_policy.sequence != last_timed_policy_sequence_) {
      mpc_timing_.Add(evaluated_policy.solve_time_ms);
      last_timed_policy_sequence_ = evaluated_policy.sequence;
    }
  }
  last_policy_ = *policy_buffer_.readFromRT();
  // 真机用单调墙钟；仿真用仿真时钟，与对应的求解节拍和物理推进保持一致。
  const double policy_age = backend_->policyAgeSeconds(now_seconds);
  const bool solver_healthy = backend_->solverHealthy();
  const bool policy_available = last_policy_.valid && solver_healthy &&
      policy_age <= safety_monitor_->limits().max_policy_age_s;

  // 起身和 MPC 活动模式都检查估计及求解健康；策略时效用于 MPC 站立和 Trot。
  // 安全故障先于本周期的步态监督处理，防止继续发出正常运动切换请求。
  if (mode_ != OperatingMode::PASSIVE &&
      mode_ != OperatingMode::CALIBRATION &&
      mode_ != OperatingMode::FAULT) {
    if (!estimate_.valid || !solver_healthy) {
      // Preserve the triggering snapshot: the next FAULT cycle intentionally
      // invalidates estimation/policy, so its diagnostics cannot explain why
      // this transition occurred. Do not replace this with later consequences.
      std::ostringstream reason;
      reason << std::setprecision(17)
             << (!estimate_.valid ? "State estimate invalid: " : "NMPC solver failure: ")
             << (!estimate_.valid ? estimate_invalid_reason : "backend unhealthy")
             << "; cycle_time=" << time.seconds()
             << "; check_time=" << now_seconds
             << "; imu_stamp=" << imu_sample_.stamp_seconds
             << "; imu_age_s=" << now_seconds - imu_sample_.stamp_seconds
             << "; imu_valid=" << imu_sample_.valid
             << "; communication_ok=" << communication_ok_
             << "; io_failures=" << consecutive_io_failures_
             << "; io_last_event=" << motor_io::EventName(static_cast<motor_io::Event>(static_cast<int>(io_last_event_)))
             << "; io_event_joint=" << io_event_joint_
             << "; io_motor_error=" << io_motor_error_
             << "; solver_healthy=" << solver_healthy
             << "; mpc_error=" << backend_->lastError()
             << "; estimate_position=" << estimate_.position.transpose()
             << "; estimate_velocity=" << estimate_.velocity_world.transpose();
      for (std::size_t i = 0; i < kJointCount; ++i) {
        if (joints_state_.valid[i] < 0.5 ||
            !std::isfinite(joints_state_.position[i]) ||
            !std::isfinite(joints_state_.velocity[i])) {
          reason << "; invalid_joint=" << i
                 << ",valid=" << joints_state_.valid[i]
                 << ",q=" << joints_state_.position[i]
                 << ",dq=" << joints_state_.velocity[i];
        }
      }
      controller_fault_reason_ = reason.str();
      RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
      TransitionTo(OperatingMode::FAULT, now_seconds);
    }
    SafetyInput safety_input;
    if (IsRealHardware() && mode_ == OperatingMode::STAND_RECOVERY)
      safety_input.recovering_calf = recovering_calf_;
    safety_input.joints = joints_state_;
    safety_input.imu = imu_sample_;
    safety_input.now_seconds = now_seconds;
    safety_input.policy_age_s = policy_age;
    safety_input.roll = estimate_.euler_zyx.z();
    safety_input.pitch = estimate_.euler_zyx.y();
    if (attitude_rate_rad_s_ > 0. && imu_fresh) {
      const auto& q = imu_sample_.orientation_wxyz;
      const auto R = Eigen::Quaterniond(q[0],q[1],q[2],q[3]).normalized().toRotationMatrix();
      const double raw_roll = std::atan2(R(2,1),R(2,2));
      const double raw_pitch = std::asin(std::clamp(-R(2,0),-1.,1.));
      if (std::abs(raw_roll)>std::abs(safety_input.roll)) safety_input.roll = raw_roll;
      if (std::abs(raw_pitch)>std::abs(safety_input.pitch)) safety_input.pitch = raw_pitch;
    }
    safety_input.horizontal_speed_m_s = estimate_.velocity_world.head<2>().norm();
    safety_input.consecutive_io_failures = consecutive_io_failures_;
    safety_input.communication_ok = communication_ok_;
    safety_input.physical_estop = physical_estop_;
    safety_input.solver_valid = solver_healthy;
    safety_input.dynamic_mode = mode_ == OperatingMode::MPC_TROT ||
                                mode_ == OperatingMode::MPC_STANCE;
    safety_input.check_effort_limit = fault_on_effort_limit_;
    if (!safety_monitor_->Evaluate(safety_input)) {
      if (controller_fault_reason_.empty()) {
        // Latch the exact safety input before FAULT invalidates the policy.
        diagnostics::ControllerCycleRecord timing;
        backend_->FillCycleTraceReferences(timing);
        // lastSolveTimeMs is an asynchronous diagnostic sample, not an input
        // to this decision and not necessarily the solve for this policy.
        std::ostringstream reason;
        reason << std::setprecision(17)
               << "Safety fault: " << safety_monitor_->reason()
               << "; mode=" << ToString(mode_)
               << "; cycle_time=" << time.seconds()
               << "; check_time=" << safety_input.now_seconds
               << "; policy_age_s=" << safety_input.policy_age_s
               << "; max_policy_age_s=" << safety_monitor_->limits().max_policy_age_s
               << "; policy_sequence=" << last_policy_.sequence
               << "; policy_valid=" << last_policy_.valid
               << "; policy_evaluated=" << evaluated
               << "; solver_healthy=" << safety_input.solver_valid
               << "; solve_start_ns=" << timing.solve_start_ns
               << "; solve_end_ns=" << timing.solve_end_ns
               << "; policy_publish_ns=" << timing.policy_publish_ns
               << "; policy_receive_ns=" << timing.policy_receive_ns
               << "; latest_solve_start_ns=" << timing.latest_solve_start_ns
               << "; latest_solve_end_ns=" << timing.latest_solve_end_ns
               << "; latest_publish_ns=" << timing.latest_publish_ns
               << "; last_solve_ms_async=" << backend_->lastSolveTimeMs()
               << "; control_period_ms=" << control_period_ms_
               << "; io_period_ms=" << io_period_ms_
               << "; io_failures=" << safety_input.consecutive_io_failures
               << "; io_last_event=" << motor_io::EventName(static_cast<motor_io::Event>(static_cast<int>(io_last_event_)))
               << "; io_event_joint=" << io_event_joint_
               << "; io_motor_error=" << io_motor_error_
               << "; communication_ok=" << safety_input.communication_ok
               << "; imu_age_s=" << safety_input.now_seconds - safety_input.imu.stamp_seconds
               << "; estimate_valid=" << estimate_.valid;
        controller_fault_reason_ = reason.str();
        RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
      } else {
        // An estimate/solver failure earlier in this cycle remains primary.
        RCLCPP_ERROR(
            get_node()->get_logger(), "Safety fault: %s",
            safety_monitor_->reason().c_str());
      }
      TransitionTo(OperatingMode::FAULT, now_seconds);
    }
  }

  // A short walk may end on the same local surface. Discard the stance fit
  // after leaving that neighbourhood, even if the robot later returns.
  if (stop_ground_stamp_s_ >= 0.0 &&
      (!estimate_.valid || now_seconds < stop_ground_stamp_s_ ||
       now_seconds - stop_ground_stamp_s_ > 5.0 ||
       (estimate_.position.head<2>() - stop_ground_xy_yaw_.head<2>()).norm() > 0.4 ||
       std::abs(std::remainder(estimate_.euler_zyx.x() - stop_ground_xy_yaw_.z(),
                               2.0 * std::acos(-1.0))) > 0.35)) {
    stop_ground_plane_.Reset();
    qualified_ground_slope_.reset();
    stop_contact_transfer_.ForgetGroundSlope();
    stop_ground_stamp_s_ = -1.0;
  }
  if (posture_recovery_ && (!imu_fresh || !policy_available || !(period.seconds() > 0. && period.seconds() <= .020))) {
    stance_support_guard_.Reset();
  }
  if (!estimate_.valid || !imu_fresh || !policy_available ||
      !(period.seconds() > 0. && period.seconds() <= .012)) {
    local_support_plane_.Reset();
    local_support_slope_.reset();
  }
  if (mode_ != OperatingMode::FAULT) {
    UpdateLocomotionSupervisor(
        now_seconds, gait_command, joy, last_policy_, policy_available, dt);
  }

  // 状态机负责起身 PD、WBC 输出和短暂失败回退；最后集中决定正常输出或安全输出。
  // state_ok 只说明状态机已处理本周期，不能替代对 PASSIVE/CALIBRATION/FAULT 的判断。
  HybridJointCommand hybrid_command;
  WbcOutput wbc;
  const bool state_ok = ApplyStateMachine(
      now_seconds, dt, joy, last_policy_, policy_available,
      hybrid_command, wbc);
  if (!state_ok || mode_ == OperatingMode::PASSIVE ||
      mode_ == OperatingMode::CALIBRATION ||
      mode_ == OperatingMode::FAULT) {
    WriteSafeCommand();
  } else {
    WriteHybridCommand(hybrid_command);
  }

  const bool monitor_plane = mode_ == OperatingMode::MPC_TROT ||
      (mode_ == OperatingMode::MPC_STANCE && gait_transition_ == GaitTransition::NONE);
  if (stop_contact_transfer_enabled_ && monitor_plane && !stop_contact_transfer_.output().active) {
    if (state_ok && wbc.valid && estimate_.valid && imu_fresh && policy_available &&
        estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff() <= .25) {
      local_support_plane_.Observe(estimate_.foot_vertical, estimator_->contactEvidence(),
          estimator_->plannedContactTrust(), wbc.qp_fz_n, now_seconds, estimate_.position.x(),
          estimate_.position.y(), period.seconds());
    } else {
      local_support_plane_.Reset();
    }
    local_support_slope_ = local_support_plane_.slope(now_seconds, estimate_.position.x(), estimate_.position.y());
  } else {
    local_support_plane_.Reset();
    local_support_slope_.reset();
  }

  if ((stop_contact_transfer_enabled_ || stance_fore_aft_hold_enabled_ || stance_recenter_ || posture_recovery_) &&
      mode_ == OperatingMode::MPC_STANCE &&
      gait_transition_ == GaitTransition::NONE) {
    const bool handoff_finished = !stance_handoff_active_ ||
        now_seconds - state_entered_seconds_ >= std::max(0.1, handoff_duration_s_);
    const bool four_support = state_ok && wbc.valid && estimate_.valid &&
        policy_available && handoff_finished && wbc.support_mode == kStanceMode &&
        last_policy_.mode == kStanceMode && !IsTrotMode(last_policy_.next_contact_mode);
    const bool quiet_four_support = four_support &&
        estimate_.velocity_world.norm() < 0.05 && estimate_.angular_velocity_world.norm() < 0.20 &&
        estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff() < 0.15 &&
        std::all_of(wbc.qp_fz_n.begin(), wbc.qp_fz_n.end(),
                    [](double modeled_load) { return modeled_load > 5.0; });
    if (stance_recenter_ || posture_recovery_) {
      const auto& feet = estimate_.foot_vertical;
      double error = std::numeric_limits<double>::quiet_NaN();
      double lateral = std::numeric_limits<double>::quiet_NaN();
      if (feet.valid && feet.horizontal_valid && feet.com_xy) {
        lateral = 0.;
        const double yaw = estimate_.euler_zyx.x();
        error = -nominal_support_offset_m_;
        for (const auto& p : feet.horizontal_m) {
          lateral += (-(p[0] - (*feet.com_xy)[0]) * std::sin(yaw) +
                       (p[1] - (*feet.com_xy)[1]) * std::cos(yaw)) / kLegCount;
          error += ((p[0] - (*feet.com_xy)[0]) * std::cos(yaw) +
                    (p[1] - (*feet.com_xy)[1]) * std::sin(yaw)) / kLegCount;
        }
      }
      if (posture_recovery_) {
        const double weight = backend_->modelInfo().robotMass * 9.81;
        const double front = wbc.qp_fz_n[0] + wbc.qp_fz_n[1];  // FR + FL
        auto unloaded = stance_height_recovery_.parked() && estimator_
            ? StanceSupportGuard::UnloadedFront(estimator_->contactEvidence(), wbc.qp_fz_n, weight)
            : std::nullopt;
        // A weak leg must be close to the plane independently supported by
        // its peers. Do not bias force onto an apparently suspended foot.
        if (unloaded && (!local_support_plane_.gaps() ||
                         std::abs((*local_support_plane_.gaps())[*unloaded]) > .010)) {
          unloaded.reset();
        }
        stance_support_guard_.Observe(four_support && imu_fresh && weight > 0.,
            estimate_.euler_zyx.y(), feet.rear_knee_clearance_m, front / weight, error, period.seconds(), unloaded);
        if (stance_support_guard_.recovering()) stance_height_recovery_.RequestParkedRecovery();
      }
      if (stance_recenter_) {
        stance_height_recovery_.ObserveCenter(quiet_four_support, error, estimate_.position.z(),
                                              estimate_.velocity_world.z(), dt, lateral);
      }
    }
    stance_fore_aft_hold_.Update(estimate_.foot_vertical, estimate_.position.x(), estimate_.position.y(),
        estimate_.euler_zyx.x(), quiet_four_support &&
        (IsBelowTrotExitThreshold(selected_velocity_intent_, trot_command_thresholds_) ||
         (posture_recovery_ && !stance_support_guard_.ready())), dt,
        stance_height_recovery_.parked(), stance_height_recovery_.centerError());
    if (stop_contact_transfer_enabled_) {
      bool loaded = quiet_four_support;
      for (std::size_t i = 0; loaded && i < kLegCount; ++i) {
        loaded = LocalSupportPlane::Loaded(estimator_->contactEvidence(), i,
            estimator_->plannedContactTrust()[i], wbc.qp_fz_n[i]);
      }
      stop_ground_plane_.Observe(estimate_.foot_vertical, dt, loaded);
    }
    if (const auto slope = stop_ground_plane_.slope()) {
      qualified_ground_slope_ = slope;
      stop_ground_xy_yaw_ << estimate_.position.head<2>(), estimate_.euler_zyx.x();
      stop_ground_stamp_s_ = now_seconds;
    } else if (qualified_ground_slope_ && !IsTrotMode(last_policy_.next_contact_mode) &&
               (!stop_ground_plane_.consistentWith(*qualified_ground_slope_) ||
                now_seconds - stop_ground_stamp_s_ > .10)) {
      // In stationary stance only bridge a short speed-noise gap. Once a
      // step starts, the existing time/distance/heading limits apply.
      qualified_ground_slope_.reset();
      stop_ground_stamp_s_ = -1.0;
    }
  } else if (gait_transition_ != GaitTransition::NONE) {
    stance_height_recovery_.ObserveCenter(false, std::numeric_limits<double>::quiet_NaN(), 0., 0., dt);
    // A cancelled start can resume the same stance. A real mode change
    // clears the captured geometry in TransitionTo().
    stance_fore_aft_hold_.Pause();
    stance_support_guard_.Reset();
  }

  // Observe the completed WBC sample so recovery requires current four-foot
  // model support, independently of the optional fresh-neutral interlock.
  if (mode_ == OperatingMode::MPC_STANCE || reverse_motion_guard_.reverseInhibited() ||
      reverse_motion_guard_.restricted()) {
    const bool quiet = mode_ == OperatingMode::MPC_STANCE && gait_transition_ == GaitTransition::NONE &&
        state_ok && estimate_.valid && imu_fresh && policy_available && last_policy_.mode == kStanceMode &&
        !IsTrotMode(last_policy_.next_contact_mode) && estimate_.velocity_world.norm() < .05 &&
        estimate_.angular_velocity_world.norm() < .35 && estimate_.euler_zyx.tail<2>().cwiseAbs().maxCoeff() < .20;
    const bool supported = quiet && wbc.valid && wbc.support_mode == kStanceMode &&
        (!posture_recovery_ || stance_support_guard_.ready()) &&
        ProneReturn::Supporting(wbc.qp_fz_n, backend_->modelInfo().robotMass * 9.81);
    const bool inhibited = reverse_motion_guard_.reverseInhibited();
    reverse_motion_guard_.ObserveStance(estimate_.position.z(), rear_calf_torque_request_ratio_,
                                        quiet, dt, nominal_height_m_, supported);
    if (inhibited && !reverse_motion_guard_.reverseInhibited())
      RCLCPP_INFO(get_node()->get_logger(), "Reverse support %s%s",
                  reverse_motion_guard_.restricted() ? "recovered at reduced speed" : "recovered",
                  guarded_rearm_ ? ", return stick to neutral" : "");
  }

  if (trace_start_ns != 0) {
    RecordCycleTrace(time, trace_start_ns, now_seconds, evaluated, policy_available, policy_age, wbc);
  }
  PublishDiagnostics(state_time, estimate_, last_policy_, wbc, planned_mode);
  // FAULT 由内部模式和安全命令处理；这里的 OK 表示完成 update，不表示机器人无故障。
  return controller_interface::return_type::OK;
}

void NmpcWbcController::RecordCycleTrace(
    const rclcpp::Time& manager_time, std::uint64_t start_ns,
    double imu_use_ros_s, bool evaluated, bool available, double policy_age, const WbcOutput& wbc) {
  diagnostics::ControllerCycleRecord record;
  record.cycle = ++cycle_trace_sequence_;
  // Keep update's ROS timestamp for context. Some ros2_control versions sample
  // a different ROS timestamp for write; align by the retained monotonic write
  // time within controller end/next-start, verified against all five fields.
  record.manager_time_ns = manager_time.nanoseconds();
  record.start_ns = start_ns;
  record.policy_sequence = last_policy_.sequence;
  record.mode = static_cast<std::uint64_t>(mode_);
  record.policy_mode = last_policy_.mode;
  record.flags = (evaluated ? 1 : 0) | (available ? 2 : 0) |
      (estimate_.valid ? 4 : 0) | (communication_ok_ ? 8 : 0) |
      (wbc.valid ? 16 : 0) | (command_output_active_ ? 32 : 0) |
      (host_total_torque_command_ ? 128 : 0);
  record.period_s = control_period_ms_ * 0.001;
  record.policy_age_s = policy_age;
  record.feedback = diagnostics::ToTraceFeedback(joints_state_);
  if (last_policy_.valid) backend_->FillCycleTraceReferences(record);
  record.wbc_command = diagnostics::ToTraceCommand(wbc.command);
  record.nominal_fz_n = last_policy_.nominalContactNormalForces();
  record.evaluated_fz_n = last_policy_.evaluatedContactNormalForces();
  record.wbc_reference_fz_n = wbc.desired_fz_n;
  record.wbc_qp_fz_n = wbc.qp_fz_n;
  record.contact_feedback_scale = wbc.contact_feedback_scale;
  record.qp_torque = wbc.trace_qp_torque;
  record.qp_pd_nominal = wbc.trace_pd_nominal;
  record.qp_pd_lower = wbc.trace_pd_lower;
  record.qp_pd_upper = wbc.trace_pd_upper;
  record.wbc_solve_ms = wbc.solve_time_ms;
  record.equality_residual = wbc.equality_residual;
  record.inequality_violation = wbc.inequality_violation;
  record.motor_pd_horizon_s = motor_pd_window_model_.horizon_seconds;
  const double handoff_phase = std::clamp(
      (imu_use_ros_s - state_entered_seconds_) / std::max(0.1, handoff_duration_s_), 0.0, 1.0);
  record.handoff_alpha = mode_ == OperatingMode::MPC_STANCE && stance_handoff_active_
      ? handoff_phase * handoff_phase * (3.0 - 2.0 * handoff_phase) : 1.0;
  // The state's latch persists after alpha reaches one. Flag only the actual
  // blending interval, so steady-stance reference checks remain eligible.
  if (record.handoff_alpha < 1.0) record.flags |= 64;
  record.imu_stamp_s = imu_sample_.stamp_seconds;
  record.imu_use_ros_s = imu_use_ros_s;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    auto& c = record.output_command;
    c.position[i] = command_interfaces_[command_interface_indices_[i][0]].get_value();
    c.velocity[i] = command_interfaces_[command_interface_indices_[i][1]].get_value();
    c.effort[i] = command_interfaces_[command_interface_indices_[i][2]].get_value();
    c.kp[i] = command_interfaces_[command_interface_indices_[i][3]].get_value();
    c.kd[i] = command_interfaces_[command_interface_indices_[i][4]].get_value();
    record.output_p[i] = c.kp[i] * (c.position[i] - joints_state_.position[i]);
    record.output_d[i] = c.kd[i] * (c.velocity[i] - joints_state_.velocity[i]);
    record.output_total[i] = c.effort[i] + record.output_p[i] + record.output_d[i];
  }
  for (std::size_t i = 0; i < 3; ++i) {
    record.base_position[i] = estimate_.position(i);
    record.base_velocity[i] = estimate_.velocity_world(i);
    record.base_euler_zyx[i] = estimate_.euler_zyx(i);
  }
  record.end_ns = diagnostics::TraceSteadyNs();
  cycle_trace_->pushUntilFaultWindowEnds(
      record, mode_ == OperatingMode::FAULT || (IsRealHardware() && startup_alignment_status_ == 6.0));
}

}  // namespace custom_dog_control

// 与插件描述 XML 配合，使 controller_manager 能按插件名创建本控制器。
PLUGINLIB_EXPORT_CLASS(
    custom_dog_control::NmpcWbcController,
    controller_interface::ControllerInterface)
