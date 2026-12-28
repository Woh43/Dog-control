#pragma once

#include "custom_dog_control/hardware/MotorIoEvent.hpp"
#include "custom_dog_control/control/AttitudeInnovation.hpp"

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/control/CalibrationGate.hpp"
#include "custom_dog_control/control/JoystickMapping.hpp"
#include "custom_dog_control/control/HostTotalTorqueCommand.hpp"
#include "custom_dog_control/control/MotionHeightGuard.hpp"
#include "custom_dog_control/control/MotionAttitudeGuard.hpp"
#include "custom_dog_control/control/ParkingSteps.hpp"
#include "custom_dog_control/control/ProneReturn.hpp"
#include "custom_dog_control/control/ReverseMotionGuard.hpp"
#include "custom_dog_control/control/SimulationEffortDelay.hpp"
#include "custom_dog_control/control/StanceForeAftHold.hpp"
#include "custom_dog_control/control/StanceSupportGuard.hpp"
#include "custom_dog_control/control/LocalSupportPlane.hpp"
#include "custom_dog_control/control/TimingStatistics.hpp"
#include "custom_dog_control/control/TrotHeightReference.hpp"
#include "custom_dog_control/diagnostics/CycleTrace.hpp"
#include "custom_dog_control/diagnostics/CycleTraceTypes.hpp"
#include "custom_dog_control/nmpc/KinematicStateEstimator.hpp"
#include "custom_dog_control/nmpc/NmpcBackend.hpp"
#include "custom_dog_control/safety/SafetyMonitor.hpp"

namespace custom_dog_control {

// ros2_control 周期入口：读反馈 -> 估计 -> 评估后台 MPC 策略 -> 安全/状态机
// -> WBC/PD 命令 -> 写接口。ROS 回调只提交快照，控制状态由 update 串行维护；
// 配置/停机在生命周期回调执行。当前 update 包含 WBC 和诊断，并非无锁无分配。
class NmpcWbcController final : public controller_interface::ControllerInterface {
 public:
  ~NmpcWbcController() override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::return_type update(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

 private:
  friend class ParkingTransitionTest;
  using RequestedMode = JoystickModeRequest;
  using JoyInput = JoystickInput;

  // 步态请求与策略生效之间的等待阶段；不能把 requested_mode 直接当接触计划。
  enum class GaitTransition : std::uint8_t {
    NONE,
    STARTING_TROT,
    STOPPING_TROT,
  };

  void ImuCallback(const sensor_msgs::msg::Imu::SharedPtr message);
  void GroundTruthCallback(const nav_msgs::msg::Odometry::SharedPtr message);
  void JoyCallback(const sensor_msgs::msg::Joy::SharedPtr message);
  void CmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr message);
  void TransitionTo(OperatingMode next, double now_seconds);
  bool ResolveInterfaceIndices();
  void ReadHardwareState();
  VelocityCommand SelectVelocityCommand(const JoyInput& joy, const VelocityCommand& cmd_vel,
                                        double now_seconds, double dt);
  struct BrakingRates { double xy, yaw; };
  BrakingRates RecoveryBrakingRates() const;
  void UpdateLocomotionSupervisor(
      double now_seconds, const VelocityCommand& command, const JoyInput& joy,
      const PolicySample& policy, bool policy_fresh, double dt);
  void WriteHybridCommand(const HybridJointCommand& command,
                          bool locomotion_output = true);
  void WriteSimulationEffort(
      const HybridJointCommand& command, bool allow_delay);
  void WriteSafeCommand(bool reset_calibration = false);
  bool ApplyStateMachine(
      double now_seconds, double dt, const JoyInput& joy,
      const PolicySample& policy, bool policy_available,
      HybridJointCommand& command, WbcOutput& wbc);
  void PublishDiagnostics(
      const rclcpp::Time& stamp, const EstimatedState& estimate,
      const PolicySample& policy, const WbcOutput& wbc,
      std::size_t estimator_contact_mode);
  bool IsRealHardware() const { return hardware_mode_ == "real"; }
  bool IsHybridSimulation() const { return hardware_mode_ == "fortress_hybrid"; }
  void RecordCycleTrace(const rclcpp::Time& manager_time, std::uint64_t start_ns,
                       double imu_use_ros_s, bool evaluated, bool available, double policy_age,
                       const WbcOutput& wbc);

  std::vector<std::string> joints_;
  std::string hardware_mode_ = "gazebo";
  std::string task_file_;
  std::string reference_file_;
  std::string urdf_file_;
  std::string generated_urdf_file_;
  bool legacy_joy_y_right_ = true;
  bool legacy_joy_layout_ = false;
  bool use_sim_ground_truth_ = true;
  double ground_truth_timeout_s_ = 0.10;
  double imu_orientation_prediction_max_s_ = 0.0;
  double imu_orientation_prediction_s_ = 0.0;

  VelocityLimits velocity_limits_;
  VelocityLimits joystick_limits_;
  double joystick_min_lateral_m_s_ = 0.0;
  double joystick_min_forward_m_s_ = 0.0;
  double joystick_min_reverse_m_s_ = 0.0;
  VelocityCommandSelector velocity_command_selector_;
  TrotCommandThresholds trot_command_thresholds_;
  double joystick_deceleration_xy_ = 0.65;
  double joystick_reverse_stop_deceleration_ = 0.0;
  double joystick_deceleration_yaw_ = 2.0;
  double command_timeout_s_ = 0.30;
  double joy_timeout_s_ = 0.30;
  double max_reference_lead_xy_m_s_ = 0.25;
  double max_reference_lead_yaw_rad_s_ = 0.40;
  ProneReturn prone_return_;
  bool completed_lie_down_ = false;
  std::optional<std::size_t> recovering_calf_;
  double calf_in_range_since_ = -1.;
  bool CheckStandEntry(double now_seconds);
  bool RecoverProneCalf(double now_seconds, bool held, HybridJointCommand& command);
  bool passive_button_held_ = false;
  bool require_stand_release_ = false;
  double lie_down_duration_s_ = 2.5;
  double lie_down_kp_ = 100.;
  double lie_down_kd_ = 2.2;
  double stand_up_duration_s_ = 2.5;
  double stand_up_settle_duration_s_ = 1.0;
  double stand_up_ready_dwell_s_ = 0.0;
  double stand_up_timeout_s_ = 0.0;
  bool fault_on_effort_limit_ = true;
  double stand_up_ready_since_s_ = -1.0;
  double stand_up_hip_kp_ = 60.0;
  double stand_up_leg_kp_ = 60.0;
  double stand_up_calf_kp_ = 30.0;
  double stand_up_kd_ = 3.0;
  double stand_up_settle_hip_kp_ = 80.0;
  double stand_up_settle_leg_kp_ = 80.0;
  double stand_up_settle_calf_kp_ = 80.0;
  double stand_up_settle_kd_ = 5.0;
  double stand_up_position_tolerance_rad_ = 0.55;
  double stand_up_velocity_tolerance_rad_s_ = 0.20;
  double stand_up_base_velocity_tolerance_m_s_ = 0.05;
  double handoff_duration_s_ = 1.0;
  bool stance_handoff_active_ = false;
  bool stop_contact_transfer_enabled_ = false;
  bool park_in_place_ = false;
  double parking_period_s_ = kTrotPeriodSeconds;
  ParkingSteps parking_steps_;
  bool stop_height_recovery_enabled_ = false;
  bool stance_fore_aft_hold_enabled_ = false;
  StanceForeAftHold stance_fore_aft_hold_;
  StanceSupportGuard stance_support_guard_;
  bool parked_recovery_trial_ = false;
  std::optional<GroundSlope> qualified_ground_slope_;
  std::size_t last_wbc_trot_diagonal_ = kStanceMode;
  StanceContactTransfer stop_contact_transfer_;
  StanceGroundPlaneReference stop_ground_plane_;
  LocalSupportPlane local_support_plane_;
  std::optional<GroundSlope> local_support_slope_;
  Eigen::Vector3d stop_ground_xy_yaw_ = Eigen::Vector3d::Zero();
  double stop_ground_stamp_s_ = -1.0;
  StanceHeightRecovery stance_height_recovery_;
  // Host-only first handoff starts from one sampled, already bounded effort,
  // never a high-gain stand PD recomputed through the delivery delay.
  HybridJointCommand host_stance_handoff_start_;
  bool host_stance_handoff_start_valid_ = false;
  double wbc_joint_stiffness_ = 0.0;
  double wbc_hip_stiffness_ = 0.0;
  // Resolved joint-side calf Kp; an omitted parameter follows thigh Kp.
  double wbc_calf_stiffness_ = 0.0;
  double wbc_joint_damping_ = 3.0;
  double stance_reanchor_distance_m_ = 1.0;
  double trot_entry_dwell_s_ = 0.15;
  double trot_exit_dwell_s_ = 0.30;
  int max_consecutive_wbc_failures_ = 1;
  int consecutive_wbc_failures_ = 0;
  double nominal_height_m_ = kDefaultNominalHeightM;
  double safe_damping_ = 1.0;
  bool simulation_passive_hold_ = true;
  double simulation_passive_hip_kp_ = 20.0;
  double simulation_passive_leg_kp_ = 60.0;
  double simulation_passive_kd_ = 3.0;
  int simulation_command_delay_cycles_ = 0;
  SimulationEffortDelay simulation_effort_delay_;
  bool command_output_active_ = false;
  // 状态驻留和输入/目标节流使用 ROS 时间；observation_time_ 单独累加控制 dt，
  // 用于 OCS2 轨迹时间轴。策略陈旧度使用后端 steady_clock，见 NmpcBackend。
  double state_entered_seconds_ = 0.0;
  double observation_time_ = 0.0;
  double last_target_update_seconds_ = -1.0;
  bool target_command_was_moving_ = false;
  std::array<double, 2> stance_anchor_xy_{};
  double last_diagnostics_seconds_ = -1.0;
  std::array<double, kJointCount> nominal_joint_positions_ = kDefaultNominalJointPositions;
  std::array<double, kJointCount> stand_up_joint_positions_{};
  std::array<double, kJointCount> passive_joint_positions_{};
  std::array<double, kJointCount> stand_start_positions_{};
  std::array<std::array<std::size_t, 5>, kJointCount> command_interface_indices_{};
  std::array<std::array<std::size_t, 5>, kJointCount> state_interface_indices_{};
  std::array<std::size_t, 3> system_command_interface_indices_{};
  std::array<std::size_t, 10> system_state_interface_indices_{};

  OperatingMode mode_ = OperatingMode::PASSIVE;
  std::string controller_fault_reason_;
  bool requires_recalibration_ = true;
  bool reset_calibration_pending_ = false;
  bool calibrated_ = false;
  double startup_alignment_status_ = 0.0;
  StartupCalibrationInputGate startup_calibration_input_gate_;
  CalibrationGate calibration_gate_;
  bool communication_ok_ = true;
  bool physical_estop_ = false;
  int consecutive_io_failures_ = 0;
  double io_period_ms_ = 0.0;
  double io_timeout_count_ = 0.0;
  double io_recovered_rounds_ = 0.0;
  double io_last_event_ = 0.0;
  double io_event_joint_ = -1.0;
  double io_motor_error_ = 0.0;
  double control_period_ms_ = 0.0;
  std::uint64_t last_timed_policy_sequence_ = 0;
  std::uint64_t gait_request_policy_sequence_ = 0;
  bool trot_enabled_ = false;
  GaitTransition gait_transition_ = GaitTransition::NONE;
  double gait_condition_since_seconds_ = -1.0;
  double last_gait_dwell_started_ros_s_ = -1.0;
  double last_gait_request_ros_s_ = -1.0;
  double last_start_cancel_ros_s_ = -1.0;
  double last_gait_confirmation_ros_s_ = -1.0;
  bool last_gait_request_trot_ = false;
  double joy_publish_to_callback_s_ = std::numeric_limits<double>::quiet_NaN();
  double joy_callback_to_update_s_ = std::numeric_limits<double>::quiet_NaN();
  // limited 是输入仲裁后的加速度斜坡；governed 再限制参考领先于实测速度的幅度。
  VelocityCommand limited_command_;
  VelocityCommand selected_velocity_intent_;
  VelocityCommand governed_command_;
  VelocityCommand last_submitted_velocity_;
  ReverseMotionGuard reverse_motion_guard_;
  bool posture_recovery_ = false;
  bool stance_recenter_ = false;
  double nominal_support_offset_m_ = 0.;
  bool guarded_rearm_ = false, reverse_from_joy_ = false;
  double reverse_block_start_ = 0.;
  double attitude_rate_rad_s_ = 0.;
  AttitudeInnovation attitude_innovation_;
  MotionHeightGuard motion_height_guard_;
  MotionAttitudeGuard attitude_guard_;
  StanceHeightRecovery motion_height_recovery_;
  bool anticipate_trot_height_ = false;
  TrotHeightReference trot_height_reference_;
  VelocityCommand recovery_velocity_;
  double rear_calf_torque_request_ratio_ = 0.0;
  JointSample joints_state_;
  ImuSample imu_sample_;
  PolicySample last_policy_;
  ocs2::vector_t measured_rbd_state_;
  EstimatedState estimate_;
  TimingWindow<512> control_timing_;
  TimingWindow<512> io_timing_;
  TimingWindow<512> mpc_timing_;
  MotorPdWindowModel motor_pd_window_model_;
  MotorPdWindowBudget motor_pd_window_budget_;
  double trot_thigh_torque_reserve_nm_ = 0.0;
  bool host_total_torque_command_ = false;
  HostTotalTorqueBudget host_total_torque_budget_;

  std::unique_ptr<NmpcBackend> backend_;
  std::unique_ptr<KinematicStateEstimator> estimator_;
  std::unique_ptr<SafetyMonitor> safety_monitor_;
  std::unique_ptr<diagnostics::CycleTrace<diagnostics::ControllerCycleRecord>> cycle_trace_;
  std::uint64_t cycle_trace_sequence_ = 0;

  // 回调与控制线程之间传递完整样本，避免读取到同一消息的部分更新字段。
  realtime_tools::RealtimeBuffer<ImuSample> imu_buffer_;
  realtime_tools::RealtimeBuffer<EstimatedState> ground_truth_buffer_;
  realtime_tools::RealtimeBuffer<JoyInput> joy_buffer_;
  realtime_tools::RealtimeBuffer<VelocityCommand> cmd_vel_buffer_;
  realtime_tools::RealtimeBuffer<PolicySample> policy_buffer_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      ground_truth_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr mode_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr
      contact_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr
      simulation_trace_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace custom_dog_control
