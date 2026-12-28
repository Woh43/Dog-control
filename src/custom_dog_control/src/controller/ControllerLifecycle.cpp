#include "custom_dog_control/controller/NmpcWbcController.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pinocchio/multibody/model.hpp>

#include "custom_dog_control/hardware/Calibration.hpp"

namespace custom_dog_control {
namespace {

std::vector<std::string> DefaultJointNames() {
  std::vector<std::string> result;
  result.reserve(kJointCount);
  for (const auto name : kJointNames) {
    result.emplace_back(name);
  }
  return result;
}

std::array<double, kJointCount> DefaultPassiveJointPositions() {
  std::array<double, kJointCount> result{};
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    std::copy(
        kProneCalibrationPose.begin(), kProneCalibrationPose.end(),
        result.begin() + leg * kJointsPerLeg);
  }
  return result;
}

}  // namespace

NmpcWbcController::~NmpcWbcController() {
  command_output_active_ = false;
  cycle_trace_.reset();
  simulation_effort_delay_.Reset();
  if (backend_) {
    backend_->Stop();
  }
  if (!generated_urdf_file_.empty()) {
    std::remove(generated_urdf_file_.c_str());
  }
}

controller_interface::CallbackReturn NmpcWbcController::on_init() {
  try {
    auto_declare<std::vector<std::string>>("joints", DefaultJointNames());
    auto_declare<std::string>("hardware_mode", "gazebo");
    auto_declare<std::string>("robot_description", "");
    auto_declare<std::string>("urdf_file", "");
    auto_declare<std::string>("task_file", "");
    auto_declare<std::string>("reference_file", "");
    auto_declare<bool>("legacy_joy_y_right", true);
    auto_declare<bool>("legacy_joy_layout", false);
    auto_declare<bool>("phone_gamepad", false);
    auto_declare<bool>("use_sim_ground_truth", true);
    auto_declare<bool>("simulation_control_trace", false);
    auto_declare<double>("ground_truth_timeout_s", 0.10);
    auto_declare<double>("imu_orientation_prediction_max_s", 0.0);
    // MPC 在后台按此频率求解；WBC 则随 controller_manager 的 update 周期执行。
    // SQP 迭代数和求解时域由 task.info 配置，两层控制频率不要混用。
    auto_declare<double>("mpc_frequency_hz", 50.0);
    auto_declare<int>("mpc_solver_threads", 0);
    auto_declare<bool>("mpc_use_friction_cone_cost", false);
    auto_declare<double>("trot_period_s", kTrotPeriodSeconds);
    auto_declare<double>("trot_double_support_s", kTrotDoubleSupportSeconds);
    auto_declare<double>("wbc_contact_force_ramp_s", 0.0);
    auto_declare<double>("trot_feedforward_transition_s", 0.0);
    auto_declare<bool>("wbc_limit_trot_contact_reference", false);
    auto_declare<bool>("wbc_redistribute_trot_load", false);
    auto_declare<bool>("wbc_smooth_static_force", false);
    auto_declare<bool>("reverse_neutral_rearm", false);
    auto_declare<bool>("posture_recovery", false);
    auto_declare<bool>("parked_recovery_trial", false);
    auto_declare<bool>("stance_recenter", false);
    auto_declare<bool>("smooth_swing_xy", false);
    auto_declare<bool>("raibert_foot_placement", false);
    auto_declare<double>("nmpc_touchdown_weight", 0.);
    auto_declare<double>("rear_touchdown_backshift_m", 0.0);
    auto_declare<double>("imu_innovation_limit_deg_s", 0.0);
    auto_declare<bool>("wbc_anticipate_trot_height", false);
    auto_declare<double>("wbc_max_contact_force_feedback_az_mps2", 0.0);
    auto_declare<bool>("stop_contact_transfer", false);
    auto_declare<bool>("stop_height_recovery", false);
    auto_declare<bool>("wbc_stance_fore_aft_hold", false);
    auto_declare<double>("safety_max_joint_velocity_rad_s", 15.0);
    auto_declare<double>("safety_max_horizontal_speed_m_s", 3.0);
    auto_declare<double>("safety_overspeed_duration_s", 0.1);
    auto_declare<double>("simulation_policy_timeout_cycles", 4.0);
    auto_declare<int>("simulation_command_delay_cycles", 0);
    auto_declare<double>("command_timeout_s", 0.30);
    auto_declare<double>("joy_timeout_s", 0.30);
    auto_declare<double>("max_reference_lead_xy_m_s", 0.25);
    auto_declare<double>("max_reference_lead_yaw_rad_s", 0.40);
    auto_declare<double>("lie_down_duration_s", 2.5);
    auto_declare<double>("lie_down_kp", 100.);
    auto_declare<double>("lie_down_kd", 2.2);
    auto_declare<double>("stand_up_duration_s", 2.50);
    auto_declare<double>("stand_up_settle_duration_s", 2.0);
    auto_declare<double>("stand_up_ready_dwell_s", 0.0);
    auto_declare<double>("stand_up_timeout_s", 0.0);
    auto_declare<bool>("fault_on_effort_limit", true);
    auto_declare<double>("stand_up_hip_kp", 45.0);
    auto_declare<double>("stand_up_leg_kp", 45.0);
    auto_declare<double>("stand_up_calf_kp", 45.0);
    auto_declare<double>("stand_up_kd", 1.5);
    auto_declare<double>("stand_up_settle_hip_kp", 55.0);
    auto_declare<double>("stand_up_settle_leg_kp", 55.0);
    auto_declare<double>("stand_up_settle_calf_kp", 55.0);
    auto_declare<double>("stand_up_settle_kd", 2.5);
    auto_declare<double>("stand_up_position_tolerance_rad", 0.55);
    auto_declare<double>("stand_up_velocity_tolerance_rad_s", 0.20);
    auto_declare<double>("stand_up_base_velocity_tolerance_m_s", 0.05);
    auto_declare<double>("handoff_duration_s", 1.0);
    auto_declare<double>("wbc_joint_stiffness", 0.0);
    auto_declare<double>("wbc_hip_stiffness", 0.0);
    // -1 preserves the previous shared thigh/calf stiffness for older profiles.
    auto_declare<double>("wbc_calf_stiffness", -1.0);
    auto_declare<double>("wbc_joint_damping", 3.0);
    auto_declare<bool>("wbc_use_joint_acceleration_decision", false);
    auto_declare<double>("wbc_handoff_preview_s", 0.0);
    auto_declare<double>("wbc_handoff_force_rate_weight", 0.0);
    auto_declare<double>("wbc_handoff_torque_weight", 0.0);
    auto_declare<double>("wbc_handoff_curve_blend", 0.0);
    auto_declare<double>("wbc_support_torque_continuity_weight", 0.0);
    auto_declare<double>("wbc_contact_normal_force_weight", -1.0);
    auto_declare<bool>("wbc_swing_calf_brake", false);
    auto_declare<double>("wbc_joint_velocity_acceleration_limit", 0.0);
    auto_declare<bool>("wbc_stance_reference_smoothing", false);
    auto_declare<bool>("wbc_nominal_joint_reference", false);
    auto_declare<double>("nmpc_cross_track_position_error_limit_m", 0.0);
    // Optional engineering delivery/hold window, not measured motor latency.
    auto_declare<double>("motor_pd_budget_horizon_s", 0.0);
    auto_declare<double>("trot_thigh_torque_reserve_nm", 0.0);
    auto_declare<double>("motor_pd_nominal_execution_time_s", 0.0);
    auto_declare<bool>("host_total_torque_command", false);
    auto_declare<std::vector<double>>("motor_pd_assumed_acceleration_rad_s2", {100.0, 100.0, 100.0});
    auto_declare<double>("wbc_nominal_height_correction_limit_mps2", 0.0);
    auto_declare<double>("estimator_planned_contact_delay_s", 0.0);
    auto_declare<double>("estimator_planned_contact_ramp_s", 0.0);
    auto_declare<bool>("estimator_contact_velocity_weighting", false);
    // Optional flat-ground no-slip sphere model, disabled for all deployments
    // unless explicitly configured. This is not a measured contact signal.
    auto_declare<double>("estimator_rolling_foot_radius_m", 0.0);
    auto_declare<double>("locomotion_max_hip_angle_rad", 0.20);
    auto_declare<double>("locomotion_joint_limit_margin_rad", 0.03);
    auto_declare<double>("stance_reanchor_distance_m", 1.0);
    auto_declare<double>("trot_entry_dwell_s", 0.15);
    auto_declare<double>("trot_exit_dwell_s", 0.30);
    auto_declare<bool>("park_in_place", true);
    const TrotCommandThresholds default_trot_thresholds;
    auto_declare<double>("trot_entry_speed_m_s", default_trot_thresholds.entry_speed_m_s);
    auto_declare<double>("trot_exit_speed_m_s", default_trot_thresholds.exit_speed_m_s);
    auto_declare<double>("trot_entry_yaw_rate_rad_s", default_trot_thresholds.entry_yaw_rate_rad_s);
    auto_declare<double>("trot_exit_yaw_rate_rad_s", default_trot_thresholds.exit_yaw_rate_rad_s);
    auto_declare<int>("max_consecutive_wbc_failures", 1);
    auto_declare<double>("nominal_height_m", kDefaultNominalHeightM);
    auto_declare<double>("safe_damping", 1.0);
    auto_declare<bool>("simulation_passive_hold", true);
    auto_declare<double>("simulation_passive_hip_kp", 20.0);
    auto_declare<double>("simulation_passive_leg_kp", 60.0);
    auto_declare<double>("simulation_passive_kd", 3.0);
    auto_declare<double>("velocity_limit_x", 3.0);
    // Missing Joy-specific limits inherit the velocity limits in older YAMLs.
    auto_declare<double>("joystick_limit_x", -1.);
    auto_declare<double>("joystick_limit_x_reverse", -1.);
    auto_declare<double>("joystick_limit_y", -1.);
    auto_declare<double>("joystick_limit_yaw", -1.);
    auto_declare<double>("joystick_min_lateral_m_s", 0.);
    auto_declare<double>("joystick_min_forward_m_s", 0.0);
    auto_declare<double>("joystick_min_reverse_m_s", 0.0);
    auto_declare<double>("velocity_limit_x_reverse", 0.10);
    auto_declare<double>("velocity_limit_y", 1.2);
    auto_declare<double>("velocity_limit_yaw", 3.0);
    auto_declare<double>("acceleration_limit_xy", 1.0);
    auto_declare<double>("acceleration_limit_x_reverse", 0.12);
    auto_declare<double>("acceleration_limit_yaw", 1.5);
    auto_declare<double>("joystick_deceleration_xy", joystick_deceleration_xy_);
    auto_declare<double>("joystick_reverse_stop_deceleration", joystick_reverse_stop_deceleration_);
    auto_declare<double>("joystick_deceleration_yaw", joystick_deceleration_yaw_);
    auto_declare<double>("joint_limit_tolerance_rad", 0.005);
    const auto& defaults = kDefaultNominalJointPositions;
    auto_declare<std::vector<double>>(
        "nominal_joint_positions",
        std::vector<double>(defaults.begin(), defaults.end()));
    // An omitted stand target inherits the nominal angles at configure time.
    auto_declare<std::vector<double>>("stand_up_joint_positions", {});
    const auto passive_defaults = DefaultPassiveJointPositions();
    auto_declare<std::vector<double>>(
        "passive_joint_positions",
        std::vector<double>(passive_defaults.begin(), passive_defaults.end()));
    return controller_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception& exception) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameter declaration failed: %s", exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
}

controller_interface::CallbackReturn NmpcWbcController::on_configure(
    const rclcpp_lifecycle::State&) {
  command_output_active_ = false;
  simulation_effort_delay_.Reset();
  host_total_torque_budget_ = {};
  host_stance_handoff_start_ = {};
  host_stance_handoff_start_valid_ = false;
  cycle_trace_.reset();
  cycle_trace_sequence_ = 0;
  try {
    const auto node = get_node();
    joints_ = node->get_parameter("joints").as_string_array();
    hardware_mode_ = node->get_parameter("hardware_mode").as_string();
    if (joints_.size() != kJointCount ||
        (hardware_mode_ != "real" && hardware_mode_ != "gazebo" &&
         hardware_mode_ != "fortress_hybrid")) {
      throw std::invalid_argument("joints must contain 12 entries and hardware_mode must be real, gazebo or fortress_hybrid");
    }
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (joints_[i] != kJointNames[i]) {
        throw std::invalid_argument("joint order must be FR, FL, RR, RL with hip, thigh, calf");
      }
    }

    legacy_joy_y_right_ = node->get_parameter("legacy_joy_y_right").as_bool();
    const bool phone_gamepad = node->get_parameter("phone_gamepad").as_bool();
    legacy_joy_layout_ = phone_gamepad || node->get_parameter("legacy_joy_layout").as_bool();
    use_sim_ground_truth_ =
        node->get_parameter("use_sim_ground_truth").as_bool();
    ground_truth_timeout_s_ =
        node->get_parameter("ground_truth_timeout_s").as_double();
    imu_orientation_prediction_max_s_ =
        node->get_parameter("imu_orientation_prediction_max_s").as_double();
    if (!std::isfinite(imu_orientation_prediction_max_s_) ||
        imu_orientation_prediction_max_s_ < 0.0 ||
        imu_orientation_prediction_max_s_ > kMaxImuOrientationPredictionSeconds) {
      throw std::invalid_argument("imu_orientation_prediction_max_s must be in [0, 0.02] s");
    }
    command_timeout_s_ = node->get_parameter("command_timeout_s").as_double();
    joy_timeout_s_ = phone_gamepad ? 0.20 : node->get_parameter("joy_timeout_s").as_double();
    max_reference_lead_xy_m_s_ =
        node->get_parameter("max_reference_lead_xy_m_s").as_double();
    max_reference_lead_yaw_rad_s_ =
        node->get_parameter("max_reference_lead_yaw_rad_s").as_double();
    lie_down_duration_s_ = node->get_parameter("lie_down_duration_s").as_double();
    lie_down_kp_ = node->get_parameter("lie_down_kp").as_double();
    lie_down_kd_ = node->get_parameter("lie_down_kd").as_double();
    if (!std::isfinite(lie_down_duration_s_) || lie_down_duration_s_ < 1. ||
        !(lie_down_kp_ > 0. && lie_down_kp_ <= 200.) ||
        !(lie_down_kd_ > 0. && lie_down_kd_ <= 10.)) {
      throw std::invalid_argument("invalid lie-down duration or joint PD gains");
    }
    stand_up_duration_s_ = node->get_parameter("stand_up_duration_s").as_double();
    stand_up_settle_duration_s_ =
        node->get_parameter("stand_up_settle_duration_s").as_double();
    stand_up_ready_dwell_s_ = node->get_parameter("stand_up_ready_dwell_s").as_double();
    stand_up_timeout_s_ = node->get_parameter("stand_up_timeout_s").as_double();
    fault_on_effort_limit_ = node->get_parameter("fault_on_effort_limit").as_bool();
    stand_up_hip_kp_ = node->get_parameter("stand_up_hip_kp").as_double();
    stand_up_leg_kp_ = node->get_parameter("stand_up_leg_kp").as_double();
    stand_up_calf_kp_ = node->get_parameter("stand_up_calf_kp").as_double();
    stand_up_kd_ = node->get_parameter("stand_up_kd").as_double();
    stand_up_settle_hip_kp_ =
        node->get_parameter("stand_up_settle_hip_kp").as_double();
    stand_up_settle_leg_kp_ =
        node->get_parameter("stand_up_settle_leg_kp").as_double();
    stand_up_settle_calf_kp_ =
        node->get_parameter("stand_up_settle_calf_kp").as_double();
    stand_up_settle_kd_ =
        node->get_parameter("stand_up_settle_kd").as_double();
    stand_up_position_tolerance_rad_ =
        node->get_parameter("stand_up_position_tolerance_rad").as_double();
    stand_up_velocity_tolerance_rad_s_ =
        node->get_parameter("stand_up_velocity_tolerance_rad_s").as_double();
    stand_up_base_velocity_tolerance_m_s_ = node->get_parameter(
        "stand_up_base_velocity_tolerance_m_s").as_double();
    handoff_duration_s_ = node->get_parameter("handoff_duration_s").as_double();
    wbc_joint_stiffness_ =
        node->get_parameter("wbc_joint_stiffness").as_double();
    wbc_hip_stiffness_ =
        node->get_parameter("wbc_hip_stiffness").as_double();
    const double configured_wbc_calf_stiffness =
        node->get_parameter("wbc_calf_stiffness").as_double();
    wbc_calf_stiffness_ = configured_wbc_calf_stiffness == -1.0
        ? wbc_joint_stiffness_ : configured_wbc_calf_stiffness;
    if (!std::isfinite(wbc_calf_stiffness_) || wbc_calf_stiffness_ < 0.0) {
      throw std::invalid_argument(
          "wbc_calf_stiffness must be finite and nonnegative, or -1 to use wbc_joint_stiffness");
    }
    wbc_joint_damping_ = node->get_parameter("wbc_joint_damping").as_double();
    stance_reanchor_distance_m_ =
        node->get_parameter("stance_reanchor_distance_m").as_double();
    trot_entry_dwell_s_ =
        node->get_parameter("trot_entry_dwell_s").as_double();
    trot_exit_dwell_s_ =
        node->get_parameter("trot_exit_dwell_s").as_double();
    trot_command_thresholds_ = {
        node->get_parameter("trot_entry_speed_m_s").as_double(),
        node->get_parameter("trot_exit_speed_m_s").as_double(),
        node->get_parameter("trot_entry_yaw_rate_rad_s").as_double(),
        node->get_parameter("trot_exit_yaw_rate_rad_s").as_double()};
    if (!trot_command_thresholds_.valid()) {
      throw std::invalid_argument("Trot thresholds must satisfy 0 < exit < entry for speed and yaw rate");
    }
    max_consecutive_wbc_failures_ =
        static_cast<int>(node->get_parameter("max_consecutive_wbc_failures").as_int());
    nominal_height_m_ = node->get_parameter("nominal_height_m").as_double();
    safe_damping_ = node->get_parameter("safe_damping").as_double();
    simulation_passive_hold_ =
        node->get_parameter("simulation_passive_hold").as_bool();
    simulation_passive_hip_kp_ =
        node->get_parameter("simulation_passive_hip_kp").as_double();
    simulation_passive_leg_kp_ =
        node->get_parameter("simulation_passive_leg_kp").as_double();
    simulation_passive_kd_ =
        node->get_parameter("simulation_passive_kd").as_double();
    const auto command_delay_cycles =
        node->get_parameter("simulation_command_delay_cycles").as_int();
    simulation_effort_delay_.Configure(command_delay_cycles);
    simulation_command_delay_cycles_ = static_cast<int>(command_delay_cycles);
    if (!std::isfinite(stand_up_duration_s_) || stand_up_duration_s_ <= 0.0 ||
        !std::isfinite(stand_up_settle_duration_s_) || stand_up_settle_duration_s_ < 0.0 ||
        !std::isfinite(stand_up_ready_dwell_s_) || stand_up_ready_dwell_s_ < 0.0 ||
        !std::isfinite(stand_up_timeout_s_) || stand_up_timeout_s_ < 0.0 ||
        (stand_up_timeout_s_ > 0.0 && stand_up_timeout_s_ <=
            std::max(0.1, stand_up_duration_s_) + stand_up_settle_duration_s_ + stand_up_ready_dwell_s_)) {
      throw std::invalid_argument("stand-up timing is invalid");
    }
    if (ground_truth_timeout_s_ <= 0.0 ||
        max_reference_lead_xy_m_s_ <= 0.0 ||
        max_reference_lead_yaw_rad_s_ <= 0.0 ||
        stand_up_hip_kp_ < 0.0 || stand_up_leg_kp_ < 0.0 ||
        stand_up_calf_kp_ < 0.0 ||
        stand_up_kd_ < 0.0 || stand_up_settle_hip_kp_ < 0.0 ||
        stand_up_settle_leg_kp_ < 0.0 ||
        stand_up_settle_calf_kp_ < 0.0 || stand_up_settle_kd_ < 0.0 ||
        stand_up_position_tolerance_rad_ <= 0.0 ||
        stand_up_velocity_tolerance_rad_s_ <= 0.0 ||
        stand_up_base_velocity_tolerance_m_s_ <= 0.0 ||
        wbc_joint_stiffness_ < 0.0 || wbc_hip_stiffness_ < 0.0 ||
        wbc_joint_damping_ < 0.0 ||
        stance_reanchor_distance_m_ <= 0.0 ||
        trot_entry_dwell_s_ < 0.0 || trot_exit_dwell_s_ < 0.0 ||
        max_consecutive_wbc_failures_ <= 0 ||
        safe_damping_ < 0.0 ||
        simulation_passive_hip_kp_ < 0.0 ||
        simulation_passive_leg_kp_ < 0.0 || simulation_passive_kd_ < 0.0) {
      throw std::invalid_argument("stand-up timing and position gains are invalid");
    }
    velocity_limits_.vx = node->get_parameter("velocity_limit_x").as_double();
    const double reverse_speed = node->get_parameter("velocity_limit_x_reverse").as_double();
    const double reverse_acceleration =
        node->get_parameter("acceleration_limit_x_reverse").as_double();
    if (!std::isfinite(reverse_speed) || reverse_speed < 0.0 ||
        !std::isfinite(reverse_acceleration) || reverse_acceleration <= 0.0) {
      throw std::invalid_argument("Reverse speed must be finite and nonnegative and reverse acceleration positive");
    }
    velocity_limits_.vx_reverse = reverse_speed;
    velocity_limits_.acceleration_x_reverse = reverse_acceleration;
    velocity_limits_.vy = node->get_parameter("velocity_limit_y").as_double();
    velocity_limits_.yaw = node->get_parameter("velocity_limit_yaw").as_double();
    velocity_limits_.acceleration_xy =
        node->get_parameter("acceleration_limit_xy").as_double();
    velocity_limits_.acceleration_yaw =
        node->get_parameter("acceleration_limit_yaw").as_double();
    const auto joy_limit = [&](const char* key, double inherited) {
      const double value = node->get_parameter(key).as_double();
      if (!std::isfinite(inherited) || inherited < 0. || !std::isfinite(value) ||
          (value < 0. && value != -1.)) {
        throw std::invalid_argument(std::string("Invalid velocity limit for ") + key);
      }
      return value == -1. ? inherited : value;
    };
    joystick_limits_ = velocity_limits_;
    joystick_limits_.vx = joy_limit("joystick_limit_x", velocity_limits_.vx);
    joystick_limits_.vx_reverse = joy_limit("joystick_limit_x_reverse", reverse_speed);
    joystick_limits_.vy = joy_limit("joystick_limit_y", velocity_limits_.vy);
    joystick_limits_.yaw = joy_limit("joystick_limit_yaw", velocity_limits_.yaw);
    const auto joy_min = [&](const char* key, double limit) {
      const double value = node->get_parameter(key).as_double();
      if (!std::isfinite(value) || value < 0. || value > limit)
        throw std::invalid_argument(std::string("Expected finite Joy threshold within axis limits: ") + key);
      return value;
    };
    joystick_min_forward_m_s_ = joy_min("joystick_min_forward_m_s", joystick_limits_.vx);
    joystick_min_reverse_m_s_ = joy_min("joystick_min_reverse_m_s", joystick_limits_.reverseSpeedLimit());
    joystick_min_lateral_m_s_ = joy_min("joystick_min_lateral_m_s", joystick_limits_.vy);
    joystick_deceleration_xy_ = node->get_parameter("joystick_deceleration_xy").as_double();
    joystick_reverse_stop_deceleration_ =
        node->get_parameter("joystick_reverse_stop_deceleration").as_double();
    joystick_deceleration_yaw_ = node->get_parameter("joystick_deceleration_yaw").as_double();
    if (!std::isfinite(joystick_deceleration_xy_) || joystick_deceleration_xy_ < 0.0 ||
        !std::isfinite(joystick_reverse_stop_deceleration_) || joystick_reverse_stop_deceleration_ < 0.0 ||
        !std::isfinite(joystick_deceleration_yaw_) || joystick_deceleration_yaw_ < 0.0) {
      throw std::invalid_argument("Joystick deceleration must be finite and nonnegative");
    }

    const auto nominal = node->get_parameter("nominal_joint_positions").as_double_array();
    if (nominal.size() != kJointCount) {
      throw std::invalid_argument("nominal_joint_positions must contain 12 values");
    }
    std::copy(nominal.begin(), nominal.end(), nominal_joint_positions_.begin());
    auto stand_up =
        node->get_parameter("stand_up_joint_positions").as_double_array();
    if (stand_up.empty()) {
      stand_up = nominal;
    }
    if (stand_up.size() != kJointCount) {
      throw std::invalid_argument("stand_up_joint_positions must contain 12 values");
    }
    std::copy(
        stand_up.begin(), stand_up.end(), stand_up_joint_positions_.begin());
    const auto passive =
        node->get_parameter("passive_joint_positions").as_double_array();
    if (passive.size() != kJointCount) {
      throw std::invalid_argument("passive_joint_positions must contain 12 values");
    }
    std::copy(passive.begin(), passive.end(), passive_joint_positions_.begin());

    const std::string share =
        ament_index_cpp::get_package_share_directory("custom_dog_control");
    task_file_ = node->get_parameter("task_file").as_string();
    reference_file_ = node->get_parameter("reference_file").as_string();
    urdf_file_ = node->get_parameter("urdf_file").as_string();
    if (task_file_.empty()) {
      task_file_ = share + "/config/nmpc/task.info";
    }
    if (reference_file_.empty()) {
      reference_file_ = share + "/config/nmpc/reference.info";
    }

    // An explicit canonical file takes precedence over the simulator's decorated
    // robot_description. Temporary plugin/config paths are not model dynamics
    // and must not force a fresh AD cache on every simulator launch.
    const std::string robot_description =
        node->get_parameter("robot_description").as_string();
    if (urdf_file_.empty() && !robot_description.empty()) {
      generated_urdf_file_ =
          "/tmp/custom_dog_control_robot_description_" + std::to_string(::getpid()) + ".urdf";
      std::ofstream urdf_stream(generated_urdf_file_);
      if (!urdf_stream) {
        throw std::runtime_error("cannot create temporary URDF from robot_description");
      }
      urdf_stream << robot_description;
      urdf_stream.close();
      urdf_file_ = generated_urdf_file_;
    }
    if (urdf_file_.empty()) {
      const std::string description_share =
          ament_index_cpp::get_package_share_directory("custom_dog_description");
      urdf_file_ = description_share + "/urdf/custom_dog.urdf";
    }

    NmpcBackendConfig backend_config;
    if (IsRealHardware()) {
      cycle_trace_ = diagnostics::CycleTrace<diagnostics::ControllerCycleRecord>::
          CreateFromEnvironment("controller.bin", 1);
    }
    backend_config.cycle_trace_enabled = cycle_trace_ && cycle_trace_->enabled();
    backend_config.use_sim_time = node->get_parameter("use_sim_time").as_bool();
    backend_config.task_file = task_file_;
    backend_config.reference_file = reference_file_;
    backend_config.urdf_file = urdf_file_;
    backend_config.frequency_hz =
        node->get_parameter("mpc_frequency_hz").as_double();
    backend_config.solver_threads = node->get_parameter("mpc_solver_threads").as_int();
    backend_config.use_friction_cone_cost = node->get_parameter("mpc_use_friction_cone_cost").as_bool();
    backend_config.trot_period_s = node->get_parameter("trot_period_s").as_double();
    backend_config.trot_double_support_s =
        node->get_parameter("trot_double_support_s").as_double();
    backend_config.trot_feedforward_transition_s =
        node->get_parameter("trot_feedforward_transition_s").as_double();
    backend_config.contact_force_ramp_s =
        node->get_parameter("wbc_contact_force_ramp_s").as_double();
    backend_config.redistribute_trot_load = node->get_parameter("wbc_redistribute_trot_load").as_bool();
    backend_config.smooth_static_force = node->get_parameter("wbc_smooth_static_force").as_bool();
    posture_recovery_ = node->get_parameter("posture_recovery").as_bool();
    parked_recovery_trial_ = !IsRealHardware() && node->get_parameter("parked_recovery_trial").as_bool();
    guarded_rearm_ = node->get_parameter("reverse_neutral_rearm").as_bool();
    const double rate = node->get_parameter("imu_innovation_limit_deg_s").as_double();
    if (!std::isfinite(rate) || rate < 0. || rate > 180.) throw std::invalid_argument("invalid AHRS correction rate");
    attitude_rate_rad_s_ = rate * std::acos(-1.) / 180.;
    backend_config.limit_trot_contact_reference =
        node->get_parameter("wbc_limit_trot_contact_reference").as_bool();
    anticipate_trot_height_ = node->get_parameter("wbc_anticipate_trot_height").as_bool();
    backend_config.max_contact_force_feedback_az_mps2 =
        node->get_parameter("wbc_max_contact_force_feedback_az_mps2").as_double();
    stop_contact_transfer_enabled_ = node->get_parameter("stop_contact_transfer").as_bool();
    stop_height_recovery_enabled_ = node->get_parameter("stop_height_recovery").as_bool();
    stance_fore_aft_hold_enabled_ = node->get_parameter("wbc_stance_fore_aft_hold").as_bool();
    backend_config.use_joint_acceleration_decision =
        node->get_parameter("wbc_use_joint_acceleration_decision").as_bool();
    backend_config.handoff_preview_s = node->get_parameter("wbc_handoff_preview_s").as_double();
    backend_config.handoff_force_rate_weight =
        node->get_parameter("wbc_handoff_force_rate_weight").as_double();
    backend_config.handoff_torque_weight =
        node->get_parameter("wbc_handoff_torque_weight").as_double();
    backend_config.handoff_curve_blend =
        node->get_parameter("wbc_handoff_curve_blend").as_double();
    backend_config.support_torque_continuity_weight =
        node->get_parameter("wbc_support_torque_continuity_weight").as_double();
    backend_config.contact_normal_force_weight =
        node->get_parameter("wbc_contact_normal_force_weight").as_double();
    backend_config.swing_calf_brake = node->get_parameter("wbc_swing_calf_brake").as_bool();
    backend_config.joint_velocity_acceleration_limit =
        node->get_parameter("wbc_joint_velocity_acceleration_limit").as_double();
    stance_recenter_ = node->get_parameter("stance_recenter").as_bool();
    backend_config.smooth_swing_xy = node->get_parameter("smooth_swing_xy").as_bool();
    backend_config.raibert_foot_placement = node->get_parameter("raibert_foot_placement").as_bool();
    park_in_place_ = node->get_parameter("park_in_place").as_bool() &&
        stop_contact_transfer_enabled_ && posture_recovery_;
    backend_config.park_in_place = park_in_place_;
    parking_period_s_ = backend_config.trot_period_s;
    backend_config.nmpc_touchdown_weight = node->get_parameter("nmpc_touchdown_weight").as_double();
    backend_config.rear_touchdown_backshift_m = node->get_parameter("rear_touchdown_backshift_m").as_double();
    backend_config.stance_reference_smoothing =
        node->get_parameter("wbc_stance_reference_smoothing").as_bool();
    backend_config.nominal_joint_reference =
        node->get_parameter("wbc_nominal_joint_reference").as_bool();
    backend_config.max_cross_track_error_m =
        node->get_parameter("nmpc_cross_track_position_error_limit_m").as_double();
    backend_config.max_nominal_height_correction_mps2 =
        node->get_parameter("wbc_nominal_height_correction_limit_mps2").as_double();
    trot_thigh_torque_reserve_nm_ = node->get_parameter("trot_thigh_torque_reserve_nm").as_double();
    motor_pd_window_model_.horizon_seconds =
        node->get_parameter("motor_pd_budget_horizon_s").as_double();
    motor_pd_window_model_.nominal_time_seconds =
        node->get_parameter("motor_pd_nominal_execution_time_s").as_double();
    host_total_torque_command_ =
        node->get_parameter("host_total_torque_command").as_bool();
    if (host_total_torque_command_ &&
        (motor_pd_window_model_.horizon_seconds != 0.0 ||
         motor_pd_window_model_.nominal_time_seconds != 0.0)) {
      throw std::invalid_argument(
          "host_total_torque_command requires motor PD horizon and nominal execution time both zero");
    }
    const auto assumed_acceleration =
        node->get_parameter("motor_pd_assumed_acceleration_rad_s2").as_double_array();
    if (assumed_acceleration.size() != 1 && assumed_acceleration.size() != 3 &&
        assumed_acceleration.size() != kJointCount) {
      throw std::invalid_argument("motor_pd_assumed_acceleration_rad_s2 needs1,3 or12 values");
    }
    for (std::size_t i = 0; i < kJointCount; ++i) {
      motor_pd_window_model_.assumed_acceleration_bound_rad_s2[i] =
          assumed_acceleration[i % assumed_acceleration.size()];
      backend_config.motion_joint_kp[i] = i % kJointsPerLeg == 0
          ? wbc_hip_stiffness_ : (i % kJointsPerLeg == 1
              ? wbc_joint_stiffness_ : wbc_calf_stiffness_);
    }
    backend_config.motion_joint_kd = wbc_joint_damping_;
    backend_config.motor_pd_window_model = motor_pd_window_model_;
    backend_config.host_total_torque_command = host_total_torque_command_;
    motor_pd_window_budget_ = {};
    backend_config.target_horizon_s = 1.0;
    backend_config.nominal_height_m = nominal_height_m_;
    backend_config.max_hip_angle_rad =
        node->get_parameter("locomotion_max_hip_angle_rad").as_double();
    backend_config.joint_limit_margin_rad =
        node->get_parameter("locomotion_joint_limit_margin_rad").as_double();
    if (backend_config.max_hip_angle_rad <= 0.0 ||
        backend_config.joint_limit_margin_rad < 0.0) {
      throw std::invalid_argument("locomotion joint safety domain is invalid");
    }
    backend_config.nominal_joint_positions = nominal_joint_positions_;

    // 先完成模型与求解器配置，再创建依赖相同模型布局的估计器和安全限值。
    // 配置失败直接拒绝生命周期切换，不能带着不完整映射进入 update。
    backend_.reset();
    estimator_.reset();
    backend_ = std::make_unique<NmpcBackend>();
    const auto validation = backend_->Configure(backend_config);
    if (!validation.ok) throw std::runtime_error(validation.Summary());
    const auto validation_summary = validation.Summary();
    EstimatorNoise estimator_noise;
    estimator_noise.contact_velocity_weighting =
        node->get_parameter("estimator_contact_velocity_weighting").as_bool();
    estimator_noise.planned_contact_delay_s =
        node->get_parameter("estimator_planned_contact_delay_s").as_double();
    estimator_noise.planned_contact_ramp_s =
        node->get_parameter("estimator_planned_contact_ramp_s").as_double();
    estimator_noise.rolling_foot_radius_m =
        node->get_parameter("estimator_rolling_foot_radius_m").as_double();
    estimator_ = std::make_unique<KinematicStateEstimator>(
        backend_->pinocchioInterface(), backend_->modelInfo(), estimator_noise);
    nominal_support_offset_m_ = estimator_->NominalSupportOffset(nominal_joint_positions_);
    estimator_->Reset(nominal_height_m_);

    SafetyLimits safety_limits;
    const double max_joint_velocity =
        node->get_parameter("safety_max_joint_velocity_rad_s").as_double();
    safety_limits.max_horizontal_speed_m_s =
        node->get_parameter("safety_max_horizontal_speed_m_s").as_double();
    safety_limits.overspeed_duration_s =
        node->get_parameter("safety_overspeed_duration_s").as_double();
    if (!std::isfinite(max_joint_velocity) || max_joint_velocity <= 0.0 ||
        !std::isfinite(safety_limits.max_horizontal_speed_m_s) ||
        safety_limits.max_horizontal_speed_m_s <= 0.0 ||
        !std::isfinite(safety_limits.overspeed_duration_s) ||
        safety_limits.overspeed_duration_s < 0.0) {
      throw std::invalid_argument("invalid motion overspeed safety limits");
    }
    // 策略容许年龄按 MPC 周期换算为秒；实机固定两周期，仿真可配置更宽裕。
    const double policy_timeout_cycles =
        IsRealHardware()
            ? 2.0
            : node->get_parameter("simulation_policy_timeout_cycles")
                  .as_double();
    if (policy_timeout_cycles < 2.0) {
      throw std::invalid_argument(
          "simulation_policy_timeout_cycles must be at least 2.0");
    }
    safety_limits.max_policy_age_s =
        policy_timeout_cycles / backend_config.frequency_hz;
    safety_limits.joint_position_tolerance_rad =
        node->get_parameter("joint_limit_tolerance_rad").as_double();
    if (safety_limits.joint_position_tolerance_rad < 0.0) {
      throw std::invalid_argument("joint_limit_tolerance_rad must be non-negative");
    }
    const auto& model = backend_->pinocchioInterface().getModel();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto joint_id = model.getJointId(joints_[i]);
      const auto q_index = model.joints[joint_id].idx_q();
      const auto v_index = model.joints[joint_id].idx_v();
      safety_limits.lower_position[i] = model.lowerPositionLimit(q_index);
      safety_limits.upper_position[i] = model.upperPositionLimit(q_index);
      safety_limits.effort_limit[i] = model.effortLimit(v_index);
      if (i % kJointsPerLeg == 1 && (!std::isfinite(trot_thigh_torque_reserve_nm_) ||
          trot_thigh_torque_reserve_nm_ < 0. || trot_thigh_torque_reserve_nm_ >= safety_limits.effort_limit[i])) {
        throw std::invalid_argument("trot_thigh_torque_reserve_nm must be in [0, thigh effort limit)");
      }
      safety_limits.velocity_limit[i] =
          std::min(max_joint_velocity, model.velocityLimit(v_index));
      if (nominal_joint_positions_[i] <= safety_limits.lower_position[i] ||
          nominal_joint_positions_[i] >= safety_limits.upper_position[i]) {
        throw std::invalid_argument("nominal joint position violates URDF limit");
      }
      if (stand_up_joint_positions_[i] <= safety_limits.lower_position[i] ||
          stand_up_joint_positions_[i] >= safety_limits.upper_position[i]) {
        throw std::invalid_argument("stand-up joint position violates URDF limit");
      }
      if (passive_joint_positions_[i] <= safety_limits.lower_position[i] ||
          passive_joint_positions_[i] >= safety_limits.upper_position[i]) {
        throw std::invalid_argument("passive joint position violates URDF limit");
      }
    }
    safety_monitor_ = std::make_unique<SafetyMonitor>(safety_limits);

    imu_subscription_ = node->create_subscription<sensor_msgs::msg::Imu>(
        "/imu", rclcpp::SensorDataQoS().keep_last(1),
        std::bind(&NmpcWbcController::ImuCallback, this, std::placeholders::_1));
    if (!IsRealHardware() && use_sim_ground_truth_) {
      ground_truth_subscription_ =
          node->create_subscription<nav_msgs::msg::Odometry>(
              "/ground_truth/odom", rclcpp::SensorDataQoS().keep_last(1),
              std::bind(
                  &NmpcWbcController::GroundTruthCallback, this,
                  std::placeholders::_1));
    }
    // Phone mode must not resume an external command when the phone stick
    // centers or the BLE link times out, even after lifecycle reconfiguration.
    cmd_vel_subscription_.reset();
    joy_subscription_ = node->create_subscription<sensor_msgs::msg::Joy>(
        phone_gamepad ? "/phone_joy" : "/joy", rclcpp::SensorDataQoS().keep_last(1),
        std::bind(&NmpcWbcController::JoyCallback, this, std::placeholders::_1));
    if (!phone_gamepad) {
      cmd_vel_subscription_ = node->create_subscription<geometry_msgs::msg::Twist>(
          "/cmd_vel", rclcpp::QoS(1),
          std::bind(&NmpcWbcController::CmdVelCallback, this, std::placeholders::_1));
    }

    mode_publisher_ = node->create_publisher<std_msgs::msg::String>(
        "~/control_mode", rclcpp::QoS(1).transient_local());
    contact_publisher_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
        "~/contact_plan", 10);
    diagnostics_publisher_ =
        node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
            "~/diagnostics", 10);
    simulation_trace_publisher_.reset();
    if (node->get_parameter("simulation_control_trace").as_bool()) {
      if (IsRealHardware()) {
        throw std::invalid_argument("simulation_control_trace is simulation-only");
      }
      simulation_trace_publisher_ =
          node->create_publisher<std_msgs::msg::Float64MultiArray>(
              "~/simulation_control_trace", rclcpp::SensorDataQoS().keep_last(1));
    }
    odom_publisher_ = node->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node);

    imu_buffer_.writeFromNonRT(ImuSample{});
    ground_truth_buffer_.writeFromNonRT(EstimatedState{});
    joy_buffer_.writeFromNonRT(JoyInput{});
    cmd_vel_buffer_.writeFromNonRT(VelocityCommand{});
    policy_buffer_.writeFromNonRT(PolicySample{});
    RCLCPP_INFO(
        node->get_logger(), "Configured custom dog model: %s",
        validation_summary.c_str());
    RCLCPP_INFO(node->get_logger(),
        "Algorithm backend: legged::LeggedInterface + legged::WeightedWbc");
    return controller_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception& exception) {
    RCLCPP_ERROR(get_node()->get_logger(), "Configuration failed: %s", exception.what());
    backend_.reset();
    estimator_.reset();
    return controller_interface::CallbackReturn::ERROR;
  }
}

controller_interface::CallbackReturn NmpcWbcController::on_activate(
    const rclcpp_lifecycle::State&) {
  command_output_active_ = false;
  simulation_effort_delay_.Reset();
  // 激活只准备控制链路，仍从 PASSIVE 开始并要求标定；启动求解器本身
  // 不授予运动权限。接口索引必须在 controller_manager 分配句柄后解析。
  if (!ResolveInterfaceIndices()) {
    return controller_interface::CallbackReturn::ERROR;
  }
  mode_ = OperatingMode::PASSIVE;
  controller_fault_reason_.clear();
  stance_handoff_active_ = false;
  requires_recalibration_ = true;
  reset_calibration_pending_ = false;
  calibration_gate_.Reset();
  startup_calibration_input_gate_.Reset();
  prone_return_.Reset();
  completed_lie_down_ = false;
  recovering_calf_.reset();
  passive_button_held_ = false;
  require_stand_release_ = false;
  estimator_->Reset(nominal_height_m_);
  backend_->InvalidateObservation();
  policy_buffer_.writeFromNonRT(PolicySample{});
  last_policy_ = PolicySample{};
  observation_time_ = 0.0;
  last_target_update_seconds_ = -1.0;
  target_command_was_moving_ = false;
  state_entered_seconds_ = get_node()->get_clock()->now().seconds();
  stand_up_ready_since_s_ = -1.0;
  limited_command_ = {};
  selected_velocity_intent_ = {};
  governed_command_ = {};
  last_submitted_velocity_ = {};
  reverse_motion_guard_.Reset();
  attitude_innovation_.Reset();
  motion_height_guard_.Reset();
  attitude_guard_.Reset();
  trot_height_reference_.Reset();
  motion_height_recovery_.Reset();
  recovery_velocity_ = {};
  rear_calf_torque_request_ratio_ = 0.0;
  velocity_command_selector_.Reset();
  consecutive_wbc_failures_ = 0;
  last_timed_policy_sequence_ = 0;
  gait_request_policy_sequence_ = 0;
  trot_enabled_ = false;
  gait_transition_ = GaitTransition::NONE;
  parking_steps_.Reset();
  last_wbc_trot_diagonal_ = kStanceMode;
  stop_contact_transfer_.Reset();
  stop_ground_plane_.Reset();
  local_support_plane_.Reset();
  local_support_slope_.reset();
  stop_ground_stamp_s_ = -1.0;
  stance_height_recovery_.Reset();
  stance_fore_aft_hold_.Reset();
  stance_support_guard_.Reset();
  qualified_ground_slope_.reset();
  gait_condition_since_seconds_ = -1.0;
  last_gait_dwell_started_ros_s_ = -1.0;
  last_gait_request_ros_s_ = -1.0;
  last_start_cancel_ros_s_ = -1.0;
  last_gait_confirmation_ros_s_ = -1.0;
  joy_publish_to_callback_s_ = std::numeric_limits<double>::quiet_NaN();
  joy_callback_to_update_s_ = std::numeric_limits<double>::quiet_NaN();
  control_timing_.Reset();
  io_timing_.Reset();
  mpc_timing_.Reset();
  if (safety_monitor_) {
    safety_monitor_->Reset();
  }
  backend_->Start();
  mode_publisher_->on_activate();
  contact_publisher_->on_activate();
  diagnostics_publisher_->on_activate();
  if (simulation_trace_publisher_) simulation_trace_publisher_->on_activate();
  odom_publisher_->on_activate();
  WriteSafeCommand();
  command_output_active_ = true;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn NmpcWbcController::on_deactivate(
    const rclcpp_lifecycle::State&) {
  command_output_active_ = false;
  simulation_effort_delay_.Reset();
  // 先把命令句柄切到安全输出，再等待求解线程退出；Stop 可能阻塞，
  // 因此放在生命周期路径，而不是周期控制路径。
  mode_ = OperatingMode::FAULT;
  WriteSafeCommand();
  if (backend_) {
    backend_->Stop();
  }
  mode_publisher_->on_deactivate();
  contact_publisher_->on_deactivate();
  diagnostics_publisher_->on_deactivate();
  if (simulation_trace_publisher_) simulation_trace_publisher_->on_deactivate();
  odom_publisher_->on_deactivate();
  return controller_interface::CallbackReturn::SUCCESS;
}

}  // namespace custom_dog_control
