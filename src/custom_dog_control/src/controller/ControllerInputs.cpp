#include "custom_dog_control/controller/NmpcWbcController.hpp"

#include <algorithm>
#include <cmath>

namespace custom_dog_control {

void NmpcWbcController::ImuCallback(
    const sensor_msgs::msg::Imu::SharedPtr message) {
  // 回调只生成输入快照，状态机与电机输出统一由 update 消费。
  // 此处不做 TF 变换，话题需提供与机体轴一致的 IMU 数据。
  ImuSample sample;
  sample.orientation_wxyz = {
      message->orientation.w, message->orientation.x,
      message->orientation.y, message->orientation.z};
  sample.angular_velocity = {
      message->angular_velocity.x, message->angular_velocity.y,
      message->angular_velocity.z};
  sample.linear_acceleration = {
      message->linear_acceleration.x, message->linear_acceleration.y,
      message->linear_acceleration.z};
  // 保留上游时间戳，不在此刷新旧数据年龄；无时间戳时才以接收时刻兜底。
  // FDILink 提供姿态帧的主机接收时刻，尚非经校时的设备采样时刻。
  const rclcpp::Time sensor_stamp(message->header.stamp);
  sample.stamp_seconds =
      sensor_stamp.nanoseconds() > 0
          ? sensor_stamp.seconds()
          : get_node()->get_clock()->now().seconds();
  sample.valid = FiniteImuSample(sample) && message->orientation_covariance[0] != -1.0;
  imu_buffer_.writeFromNonRT(sample);
}

void NmpcWbcController::GroundTruthCallback(
    const nav_msgs::msg::Odometry::SharedPtr message) {
  EstimatedState sample;
  sample.position = {
      message->pose.pose.position.x,
      message->pose.pose.position.y,
      message->pose.pose.position.z};
  Eigen::Quaterniond orientation(
      message->pose.pose.orientation.w,
      message->pose.pose.orientation.x,
      message->pose.pose.orientation.y,
      message->pose.pose.orientation.z);
  if (std::isfinite(orientation.norm()) && orientation.norm() > 1e-6) {
    orientation.normalize();
    sample.euler_zyx = EulerZyxFromRotation(orientation.toRotationMatrix());
  }
  // 此入口对应本项目 Gazebo 真值话题，直接把 twist 当世界系速度使用。
  // 接入其他 Odometry 发布器时需核对其 twist 坐标系，不能只匹配消息类型。
  sample.velocity_world = {
      message->twist.twist.linear.x,
      message->twist.twist.linear.y,
      message->twist.twist.linear.z};
  sample.angular_velocity_world = {
      message->twist.twist.angular.x,
      message->twist.twist.angular.y,
      message->twist.twist.angular.z};
  sample.stamp_seconds = get_node()->get_clock()->now().seconds();
  sample.valid = sample.position.allFinite() &&
                 sample.euler_zyx.allFinite() &&
                 sample.velocity_world.allFinite() &&
                 sample.angular_velocity_world.allFinite();
  ground_truth_buffer_.writeFromNonRT(sample);
}

void NmpcWbcController::JoyCallback(
    const sensor_msgs::msg::Joy::SharedPtr message) {
  JoyInput input = MapJoystickInput(
      message->axes, message->buttons, joystick_limits_, legacy_joy_layout_,
      legacy_joy_y_right_, get_node()->get_clock()->now().seconds(), joystick_min_forward_m_s_,
      joystick_min_reverse_m_s_, joystick_min_lateral_m_s_);
  const auto& source_stamp = message->header.stamp;
  if (source_stamp.sec >= 0 && source_stamp.nanosec < 1000000000U) {
    input.source_stamp_seconds = source_stamp.sec + 1e-9 * source_stamp.nanosec;
  }
  joy_buffer_.writeFromNonRT(input);
}

void NmpcWbcController::CmdVelCallback(
    const geometry_msgs::msg::Twist::SharedPtr message) {
  VelocityCommand command;
  command.vx = message->linear.x;
  command.vy = message->linear.y;
  command.yaw = message->angular.z;
  command.stamp_seconds = get_node()->get_clock()->now().seconds();
  command.active = std::isfinite(command.vx) && std::isfinite(command.vy) &&
      std::isfinite(command.yaw);
  if (!command.active) command = {};
  cmd_vel_buffer_.writeFromNonRT(ClampVelocity(command, velocity_limits_));
}

VelocityCommand NmpcWbcController::SelectVelocityCommand(
    const JoyInput& joy, const VelocityCommand& cmd_vel, double now_seconds, double dt) {
  const auto selected = velocity_command_selector_.Select(
      joy, cmd_vel, now_seconds, joy_timeout_s_, command_timeout_s_);
  const auto& limits = velocity_command_selector_.last_source_was_joystick()
      ? joystick_limits_ : velocity_limits_;
  selected_velocity_intent_ = ClampVelocity(selected, limits);
  if (prone_return_.pending() || mode_ == OperatingMode::LIE_DOWN ||
      mode_ == OperatingMode::STAND_RECOVERY) {
    // Neither the stick nor /cmd_vel may restart a gait during manual parking.
    selected_velocity_intent_ = {};
  }
  auto target = selected_velocity_intent_;
  if (park_in_place_ && mode_ == OperatingMode::MPC_TROT && !trot_enabled_) {
    target = {};  // Explicit stance: brake even if a stick is still held.
  }
  if (guarded_rearm_ && reverse_motion_guard_.waitingNeutral()) {
    const auto& input = reverse_from_joy_ ? joy.velocity : cmd_vel;
    const double stamp = reverse_from_joy_ ? joy.stamp_seconds : cmd_vel.stamp_seconds;
    const double age = now_seconds - stamp;
    if (reverse_motion_guard_.ObserveNeutral(stamp,
            input.active && age >= 0 && age <= (reverse_from_joy_ ? joy_timeout_s_ : command_timeout_s_)
            && (!reverse_from_joy_ || !joy.step_in_place)
            && target.vx >= 0. && input.vy == 0. && input.yaw == 0., input.vx)) {
      limited_command_.vx = std::max(0., limited_command_.vx);
      RCLCPP_INFO(get_node()->get_logger(), "Reverse ready after neutral");
    }
  }
  target.vx = reverse_motion_guard_.LimitRequest(target.vx);
  // Bound the combined demand at a foot, using v + omega x r. Pure
  // translation and pure rotation retain their independently configured limits.
  const double translation = std::hypot(target.vx, target.vy);
  if (translation > 0.0 && target.yaw != 0.0) {
    double radius = 0.30;
    if (estimate_.foot_vertical.horizontal_valid) {
      for (const auto& foot : estimate_.foot_vertical.horizontal_m) {
        radius = std::max(radius, std::hypot(foot[0], foot[1]));
      }
    }
    const double foot_speed = translation + radius * std::abs(target.yaw);
    const double budget = std::max({translation, limits.vx, limits.vy, radius * limits.yaw});
    const double scale = std::min(1.0, budget / foot_speed);
    target.vx *= scale;
    target.vy *= scale;
    target.yaw *= scale;
  }
  const double previous_vx = limited_command_.vx;
  const double reverse_acceleration = velocity_limits_.acceleration_x_reverse.value_or(
      velocity_limits_.acceleration_xy);
  const bool use_reverse_braking = velocity_limits_.acceleration_xy == 0.0 && previous_vx < 0.0 &&
      target.vx >= previous_vx;
  // A profile can disable forward acceleration and still allow reverse.
  // Its reverse rate must also be able to return the longitudinal command to zero.
  const double target_vx = use_reverse_braking ? std::min(0.0, target.vx) : target.vx;
  const double longitudinal_acceleration = use_reverse_braking
      ? reverse_acceleration : velocity_limits_.acceleration_xy;
  if (velocity_command_selector_.last_source_was_joystick()) {
    // During stance the backend holds a zero reference while the gait gate
    // uses the joystick ramp. Rebase braking only once locomotion is active.
    const auto& submitted = mode_ == OperatingMode::MPC_TROT
                                ? last_submitted_velocity_ : limited_command_;
    const bool allow_floor = attitude_guard_.allowForwardFloor() && !motion_height_guard_.active() &&
        !reverse_motion_guard_.braking();
    // Use a dedicated release rate only for straight reverse stops. Do not
    // change the rates for reversals, turning, or supervised recovery.
    const bool reverse_stop = previous_vx < 0. && target.vx == 0. && target.vy == 0. && target.yaw == 0. &&
        submitted.vy == 0. && submitted.yaw == 0. && !attitude_guard_.active() &&
        !motion_height_guard_.active() && !reverse_motion_guard_.braking();
    const double brake_x = reverse_stop && joystick_reverse_stop_deceleration_ > 0.
        ? joystick_reverse_stop_deceleration_ : joystick_deceleration_xy_;
    limited_command_.vx = SlewJoystickAxis(previous_vx, target_vx, submitted.vx,
        longitudinal_acceleration, brake_x, dt,
        velocity_limits_.acceleration_x_reverse,
        allow_floor ? joystick_min_forward_m_s_ : 0., allow_floor ? joystick_min_reverse_m_s_ : 0.);
    limited_command_.vy = SlewJoystickAxis(limited_command_.vy, target.vy, submitted.vy,
        velocity_limits_.acceleration_xy, joystick_deceleration_xy_, dt, std::nullopt,
        allow_floor ? joystick_min_lateral_m_s_ : 0., allow_floor ? joystick_min_lateral_m_s_ : 0.);
    limited_command_.yaw = SlewJoystickAxis(limited_command_.yaw, target.yaw, submitted.yaw,
        velocity_limits_.acceleration_yaw, joystick_deceleration_yaw_, dt);
  } else {
    limited_command_ = SlewVelocity(limited_command_, target, velocity_limits_, dt);
    if (use_reverse_braking) {
      limited_command_.vx = Slew(previous_vx, target_vx, longitudinal_acceleration, dt);
    }
  }
  limited_command_.stamp_seconds = now_seconds;
  // 输入超时先按加速度限制减速。斜坡输出仍在运动时保持 active，
  // 避免步态监督器在速度尚未降下来时就插入全支撑。
  limited_command_.active =
      target.active || !IsBelowTrotExitThreshold(limited_command_, trot_command_thresholds_);
  return limited_command_;
}

}  // namespace custom_dog_control
