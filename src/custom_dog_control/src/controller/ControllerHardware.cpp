#include "custom_dog_control/controller/NmpcWbcController.hpp"

#include <algorithm>
#include <cmath>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include "custom_dog_control/control/JointCommandUtils.hpp"

namespace custom_dog_control {

controller_interface::InterfaceConfiguration
NmpcWbcController::command_interface_configuration() const {
  // 真机与 motor-PD 仿真传递相同五分量命令；旧 effort 仿真在主控合成。
  controller_interface::InterfaceConfiguration configuration;
  configuration.type =
      controller_interface::interface_configuration_type::INDIVIDUAL;
  if (IsRealHardware() || IsHybridSimulation()) {
    configuration.names.reserve(kJointCount * 5 + 3);
    for (const auto& joint : joints_) {
      configuration.names.push_back(joint + "/position");
      configuration.names.push_back(joint + "/velocity");
      configuration.names.push_back(joint + "/effort");
      configuration.names.push_back(joint + "/kp");
      configuration.names.push_back(joint + "/kd");
    }
    if (IsRealHardware()) {
      configuration.names.push_back("custom_dog/calibrate");
      configuration.names.push_back("custom_dog/emergency_stop");
      configuration.names.push_back("custom_dog/motion_enabled");
    } else {
      configuration.names.push_back("custom_dog/simulation_motor_mode");
    }
  } else {
    configuration.names.reserve(kJointCount);
    for (const auto& joint : joints_) {
      configuration.names.push_back(joint + "/effort");
    }
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
NmpcWbcController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration configuration;
  configuration.type =
      controller_interface::interface_configuration_type::INDIVIDUAL;
  if (IsRealHardware()) {
    configuration.names.reserve(kJointCount * 5 + system_state_interface_indices_.size());
    for (const auto& joint : joints_) {
      configuration.names.push_back(joint + "/position");
      configuration.names.push_back(joint + "/velocity");
      configuration.names.push_back(joint + "/effort");
      configuration.names.push_back(joint + "/temperature");
      configuration.names.push_back(joint + "/valid");
    }
    configuration.names.push_back("custom_dog/calibrated");
    configuration.names.push_back("custom_dog/communication_ok");
    configuration.names.push_back("custom_dog/physical_estop");
    configuration.names.push_back("custom_dog/io_period_ms");
    configuration.names.push_back("custom_dog/io_timeout_count");
    configuration.names.push_back("custom_dog/startup_alignment");
    configuration.names.push_back("custom_dog/io_recovered_rounds");
    configuration.names.push_back("custom_dog/io_last_event");
    configuration.names.push_back("custom_dog/io_event_joint");
    configuration.names.push_back("custom_dog/io_motor_error");
  } else {
    configuration.names.reserve(kJointCount * 3);
    for (const auto& joint : joints_) {
      configuration.names.push_back(joint + "/position");
      configuration.names.push_back(joint + "/velocity");
      configuration.names.push_back(joint + "/effort");
    }
  }
  return configuration;
}

// 管理器借出接口的顺序不属于本包契约：激活时按完整名称查找，周期路径仅访问缓存下标。
// 累积 valid 时把查找放在 && 左侧，确保一次缺失后仍检查并报告其余接口。
bool NmpcWbcController::ResolveInterfaceIndices() {
  const auto find_command = [this](const std::string& name, std::size_t& index) {
    for (std::size_t i = 0; i < command_interfaces_.size(); ++i) {
      if (command_interfaces_[i].get_name() == name) {
        index = i;
        return true;
      }
    }
    RCLCPP_ERROR(get_node()->get_logger(), "Missing command interface: %s", name.c_str());
    return false;
  };
  const auto find_state = [this](const std::string& name, std::size_t& index) {
    for (std::size_t i = 0; i < state_interfaces_.size(); ++i) {
      if (state_interfaces_[i].get_name() == name) {
        index = i;
        return true;
      }
    }
    RCLCPP_ERROR(get_node()->get_logger(), "Missing state interface: %s", name.c_str());
    return false;
  };

  // 列顺序与下面 ReadHardwareState/WriteHybridCommand 的固定下标必须一起维护。
  const std::array<std::string, 5> real_command_types = {
      "position", "velocity", "effort", "kp", "kd"};
  const std::array<std::string, 5> real_state_types = {
      "position", "velocity", "effort", "temperature", "valid"};
  const std::array<std::string, 3> simulation_state_types = {
      "position", "velocity", "effort"};

  bool valid = true;
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    if (IsRealHardware() || IsHybridSimulation()) {
      for (std::size_t type = 0; type < real_command_types.size(); ++type) {
        valid = find_command(
                    joints_[joint] + "/" + real_command_types[type],
                    command_interface_indices_[joint][type]) && valid;
      }
    } else {
      valid = find_command(
                  joints_[joint] + "/effort",
                  command_interface_indices_[joint][0]) && valid;
    }
    if (IsRealHardware()) {
      for (std::size_t type = 0; type < real_state_types.size(); ++type) {
        valid = find_state(
                    joints_[joint] + "/" + real_state_types[type],
                    state_interface_indices_[joint][type]) && valid;
      }
    } else {
      for (std::size_t type = 0; type < simulation_state_types.size(); ++type) {
        valid = find_state(
                    joints_[joint] + "/" + simulation_state_types[type],
                    state_interface_indices_[joint][type]) && valid;
      }
    }
  }

  if (IsRealHardware()) {
    const std::array<std::string, 3> system_commands = {
        "custom_dog/calibrate", "custom_dog/emergency_stop",
        "custom_dog/motion_enabled"};
    const std::array<std::string, 10> system_states = {
        "custom_dog/calibrated", "custom_dog/communication_ok",
        "custom_dog/physical_estop", "custom_dog/io_period_ms",
        "custom_dog/io_timeout_count", "custom_dog/startup_alignment",
        "custom_dog/io_recovered_rounds", "custom_dog/io_last_event",
        "custom_dog/io_event_joint", "custom_dog/io_motor_error"};
    for (std::size_t i = 0; i < system_commands.size(); ++i) {
      valid = find_command(system_commands[i], system_command_interface_indices_[i]) && valid;
    }
    for (std::size_t i = 0; i < system_states.size(); ++i) {
      valid = find_state(system_states[i], system_state_interface_indices_[i]) && valid;
    }
  }
  if (IsHybridSimulation()) {
    valid = find_command("custom_dog/simulation_motor_mode",
                         system_command_interface_indices_[0]) && valid;
  }
  return valid;
}

void NmpcWbcController::ReadHardwareState() {
  if (IsRealHardware()) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      joints_state_.position[i] = state_interfaces_[state_interface_indices_[i][0]].get_value();
      joints_state_.velocity[i] = state_interfaces_[state_interface_indices_[i][1]].get_value();
      joints_state_.effort[i] = state_interfaces_[state_interface_indices_[i][2]].get_value();
      joints_state_.temperature[i] = state_interfaces_[state_interface_indices_[i][3]].get_value();
      joints_state_.valid[i] = state_interfaces_[state_interface_indices_[i][4]].get_value();
    }
    calibrated_ = state_interfaces_[system_state_interface_indices_[0]].get_value() > 0.5;
    communication_ok_ = state_interfaces_[system_state_interface_indices_[1]].get_value() > 0.5;
    physical_estop_ = state_interfaces_[system_state_interface_indices_[2]].get_value() > 0.5;
    io_period_ms_ = state_interfaces_[system_state_interface_indices_[3]].get_value();
    io_timeout_count_ = state_interfaces_[system_state_interface_indices_[4]].get_value();
    startup_alignment_status_ = state_interfaces_[system_state_interface_indices_[5]].get_value();
    io_recovered_rounds_ = state_interfaces_[system_state_interface_indices_[6]].get_value();
    io_last_event_ = state_interfaces_[system_state_interface_indices_[7]].get_value();
    io_event_joint_ = state_interfaces_[system_state_interface_indices_[8]].get_value();
    io_motor_error_ = state_interfaces_[system_state_interface_indices_[9]].get_value();
    consecutive_io_failures_ =
        communication_ok_ ? 0 : consecutive_io_failures_ + 1;
  } else {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      joints_state_.position[i] = state_interfaces_[state_interface_indices_[i][0]].get_value();
      joints_state_.velocity[i] = state_interfaces_[state_interface_indices_[i][1]].get_value();
      joints_state_.effort[i] = state_interfaces_[state_interface_indices_[i][2]].get_value();
      // 仿真无电机温度或通信有效性通道；这些是占位状态，不是传感器测量。
      joints_state_.temperature[i] = 0.0;
      joints_state_.valid[i] = 1.0;
    }
    calibrated_ = true;
    startup_alignment_status_ = 0.0;
    communication_ok_ = true;
    physical_estop_ = false;
    consecutive_io_failures_ = 0;
  }
}

void NmpcWbcController::WriteHybridCommand(
    const HybridJointCommand& command, bool locomotion_output) {
  rear_calf_torque_request_ratio_ = 0.0;
  motor_pd_window_budget_ = {};
  motor_pd_window_budget_.scale.fill(1.0);
  host_total_torque_budget_ = {};
  HybridJointCommand bounded;
  const HybridJointCommand* selected = &command;
  const bool locomotion = locomotion_output &&
      (mode_ == OperatingMode::MPC_STANCE || mode_ == OperatingMode::MPC_TROT);
  if (locomotion && host_total_torque_command_) {
    // Compose only after handoff/fallback, with exactly this host sample. The
    // transmitted packet has zero motor gains, so delayed q/dq cannot enlarge
    // its request. Preserve raw/sent/scale diagnostics before hardware staging.
    if (!BoundedHostTotalTorqueCommand(
            command, joints_state_, safety_monitor_->limits().effort_limit,
            bounded, &host_total_torque_budget_)) {
      controller_fault_reason_ = "Invalid host total-torque command";
      RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
      TransitionTo(OperatingMode::FAULT, get_node()->get_clock()->now().seconds());
      WriteSafeCommand();
      return;
    }
    selected = &bounded;
  } else if (locomotion && motor_pd_window_model_.horizon_seconds > 0.0) {
    SignedMotorPdBudget signed_budget;
    if (!BoundedSignedMotorPdCommand(
            command, joints_state_, safety_monitor_->limits().effort_limit,
            motor_pd_window_model_, bounded, &signed_budget)) {
      controller_fault_reason_ = "Invalid delay-aware motor-PD command budget";
      RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
      TransitionTo(OperatingMode::FAULT, get_node()->get_clock()->now().seconds());
      WriteSafeCommand();
      return;
    }
    motor_pd_window_budget_.total_bound_nm = signed_budget.total_abs_bound_nm;
    motor_pd_window_budget_.scale = signed_budget.scale;
    selected = &bounded;
  } else if (locomotion && mode_ == OperatingMode::MPC_TROT && trot_thigh_torque_reserve_nm_ > 0. &&
             (IsRealHardware() || IsHybridSimulation())) {
    // Reserve headroom for the change in motor PD before a new packet
    // arrives. Keep q/dq unchanged and scale FF, Kp and Kd together. This
    // sampled budget does not bound an arbitrary impact after sampling.
    auto limits = safety_monitor_->limits().effort_limit;
    for (std::size_t i = 1; i < kJointCount; i += kJointsPerLeg) limits[i] -= trot_thigh_torque_reserve_nm_;
    if (!DelayAwareBoundedMotorPdCommand(command, joints_state_, limits, motor_pd_window_model_,
                                        bounded, &motor_pd_window_budget_)) {
      controller_fault_reason_ = "Invalid sampled Trot motor-PD command budget";
      RCLCPP_ERROR(get_node()->get_logger(), "%s", controller_fault_reason_.c_str());
      TransitionTo(OperatingMode::FAULT, get_node()->get_clock()->now().seconds());
      WriteSafeCommand();
      return;
    }
    selected = &bounded;
  } else if (motor_pd_window_model_.horizon_seconds > 0.0) {
    // Preserve the previous sampled L1 boundary for startup/passive/safe
    // output even when the actuator's instantaneous recheck is signed.
    // Invalid safe feedback clears the packet directly, without recursion.
    if (!BoundedMotorPdCommand(command, joints_state_,
            safety_monitor_->limits().effort_limit, bounded)) bounded = {};
    selected = &bounded;
  }
  const auto& output = *selected;
  if (locomotion) {
    const auto& effort_limits = safety_monitor_->limits().effort_limit;
    // Preserve the original sampled demand for the rear-calf brake even
    // when the same packet is now budgeted before hardware staging.
    const auto& guard_request = !host_total_torque_command_ && motor_pd_window_model_.horizon_seconds == 0.
        ? command : output;
    for (const std::size_t leg : {2u, 3u}) {
      const std::size_t joint = (leg + 1) * kJointsPerLeg - 1;
      const double total = EquivalentEffort(guard_request, joints_state_, joint);
      if (std::isfinite(total) && effort_limits[joint] > 0.0) {
        rear_calf_torque_request_ratio_ = std::max(
            rear_calf_torque_request_ratio_, std::abs(total) / effort_limits[joint]);
      }
    }
  }
  if (IsRealHardware() || IsHybridSimulation()) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      command_interfaces_[command_interface_indices_[i][0]].set_value(output.position[i]);
      command_interfaces_[command_interface_indices_[i][1]].set_value(output.velocity[i]);
      command_interfaces_[command_interface_indices_[i][2]].set_value(output.effort[i]);
      command_interfaces_[command_interface_indices_[i][3]].set_value(output.kp[i]);
      command_interfaces_[command_interface_indices_[i][4]].set_value(output.kd[i]);
    }
    if (IsHybridSimulation()) {
      const bool motion = mode_ == OperatingMode::STAND_UP ||
          mode_ == OperatingMode::MPC_STANCE || mode_ == OperatingMode::MPC_TROT;
      command_interfaces_[system_command_interface_indices_[0]].set_value(
          command_output_active_ && motion ? 2.0 : 1.0);
      return;
    }
    double calibration = mode_ == OperatingMode::CALIBRATION ? 1.0 : 0.0;
    // 标定命令约定：1 请求标定，0 不请求，-1 清除旧标定；复位只发送一个周期。
    if (reset_calibration_pending_) {
      calibration = -1.0;
      reset_calibration_pending_ = false;
    }
    command_interfaces_[system_command_interface_indices_[0]].set_value(calibration);
    command_interfaces_[system_command_interface_indices_[1]].set_value(
        mode_ == OperatingMode::FAULT ? 1.0 : 0.0);
    const bool motion_enabled = locomotion_output && (
        mode_ == OperatingMode::STAND_UP || mode_ == OperatingMode::LIE_DOWN ||
        mode_ == OperatingMode::STAND_RECOVERY ||
        mode_ == OperatingMode::MPC_STANCE ||
        mode_ == OperatingMode::MPC_TROT);
    command_interfaces_[system_command_interface_indices_[2]].set_value(
        motion_enabled ? 1.0 : 0.0);
  } else {
    WriteSimulationEffort(output, true);
  }
}

void NmpcWbcController::WriteSimulationEffort(
    const HybridJointCommand& command, bool allow_delay) {
  const auto& effort_limits = safety_monitor_->limits().effort_limit;
  SimulationEffortDelay::Effort effort;
  // Delay the final saturated torque, including PD evaluated from this cycle's
  // sample. Delaying only q_des or feedforward would model a different plant.
  for (std::size_t i = 0; i < kJointCount; ++i) {
    effort[i] = BoundedEquivalentEffort(command, joints_state_, i, effort_limits[i]);
  }
  const bool motion_mode =
      mode_ == OperatingMode::STAND_UP || mode_ == OperatingMode::MPC_STANCE ||
      mode_ == OperatingMode::MPC_TROT;
  const auto output = simulation_effort_delay_.Process(
      effort, allow_delay && command_output_active_ && motion_mode);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    command_interfaces_[command_interface_indices_[i][0]].set_value(output[i]);
  }
}

void NmpcWbcController::WriteSafeCommand(bool reset_calibration) {
  rear_calf_torque_request_ratio_ = 0.0;
  host_total_torque_budget_ = {};
  motor_pd_window_budget_ = {};
  motor_pd_window_budget_.scale.fill(1.0);
  simulation_effort_delay_.Reset();
  // 真机 PASSIVE/CALIBRATION/FAULT 关闭常规 motion_enabled。
  // 仅启动预对位有硬件内部固定小力矩例外；FAULT 仍取消该过程并退零。
  // 仿真可用阻尼，且只有仿真 PASSIVE 可选固定趴姿保持。
  HybridJointCommand command;
  const bool hold_simulation_pose =
      !IsRealHardware() && mode_ == OperatingMode::PASSIVE &&
      simulation_passive_hold_;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    if (hold_simulation_pose) {
      command.position[i] = passive_joint_positions_[i];
      command.kp[i] =
          (i % 3 == 0) ? simulation_passive_hip_kp_
                       : simulation_passive_leg_kp_;
      command.kd[i] = simulation_passive_kd_;
    } else {
      command.position[i] = std::isfinite(joints_state_.position[i])
                                ? joints_state_.position[i]
                                : 0.0;
      command.kd[i] = safe_damping_;
    }
  }
  // 合并请求而非覆盖，保留尚未发送到硬件的标定复位脉冲。
  reset_calibration_pending_ = reset_calibration_pending_ || reset_calibration;
  if (IsRealHardware() || IsHybridSimulation()) {
    WriteHybridCommand(command, false);
  } else {
    // Safety output takes effect this cycle; never enqueue it behind motion.
    WriteSimulationEffort(command, false);
  }
}

}  // namespace custom_dog_control
