#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace custom_dog_control {

constexpr std::size_t kLegCount = 4;
inline constexpr std::array<double, kLegCount> kUnrecordedContactNormalForce = {
    std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN()};
constexpr std::size_t kJointsPerLeg = 3;
constexpr std::size_t kJointCount = kLegCount * kJointsPerLeg;
constexpr std::size_t kCentroidalStateDim = 24;
constexpr std::size_t kCentroidalInputDim = 24;
constexpr std::size_t kStanceMode = 15U;
constexpr std::size_t kTrotFrRlMode = 9U;
constexpr std::size_t kTrotFlRrMode = 6U;
// Default contact period; a configured period stays fixed for one lifecycle.
// Gait changes are applied by the solver's synchronized module.
constexpr double kTrotPeriodSeconds = 0.60;
constexpr double kTrotDoubleSupportSeconds = 0.05;
constexpr double kTrotHalfPeriodSeconds = kTrotPeriodSeconds / 2.0;

// 控制器/硬件数组的唯一顺序：FR、FL、RR、RL，每腿 hip、thigh、calf。
// Pinocchio/OCS2 的内部顺序可能不同，跨边界必须使用模型校验得到的映射。
inline constexpr std::array<std::string_view, kJointCount> kJointNames = {
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"};

inline constexpr std::array<std::string_view, kLegCount> kFootFrameNames = {
    "FR_foot", "FL_foot", "RR_foot", "RL_foot"};

// 与 controllers.yaml 的 32 cm 几何站姿同步，供未指定站姿参数时使用。
inline constexpr double kDefaultNominalHeightM = 0.32;
inline constexpr auto kDefaultNominalJointPositions = [] {
  constexpr std::array<double, kJointsPerLeg> angles{0.0, 0.848642630032, -1.587837621853};
  std::array<double, kJointCount> positions{};
  for (std::size_t i = 0; i < positions.size(); ++i) {
    positions[i] = angles[i % kJointsPerLeg];
  }
  return positions;
}();

enum class OperatingMode : std::uint8_t {
  PASSIVE = 0,
  CALIBRATION,
  STAND_UP,
  MPC_STANCE,
  MPC_TROT,
  FAULT,
  LIE_DOWN,
  STAND_RECOVERY,  // Append only: persisted trace mode IDs must stay stable.
};

inline constexpr std::string_view ToString(OperatingMode mode) {
  switch (mode) {
    case OperatingMode::PASSIVE:
      return "PASSIVE";
    case OperatingMode::CALIBRATION:
      return "CALIBRATION";
    case OperatingMode::STAND_UP:
      return "STAND_UP";
    case OperatingMode::MPC_STANCE:
      return "MPC_STANCE";
    case OperatingMode::MPC_TROT:
      return "MPC_TROT";
    case OperatingMode::FAULT:
      return "FAULT";
    case OperatingMode::LIE_DOWN:
      return "LIE_DOWN";
    case OperatingMode::STAND_RECOVERY:
      return "STAND_RECOVERY";
  }
  return "UNKNOWN";
}

// 航向对齐的水平速度：x 向前、y 向左（m/s）；yaw 是偏航角速度（rad/s）。
// active 表示输入通道有效，不代表状态机已允许运动；时间戳用于输入超时。
struct VelocityCommand {
  double vx = 0.0;
  double vy = 0.0;
  double yaw = 0.0;
  double stamp_seconds = 0.0;
  bool active = false;
};

struct VelocityLimits {
  double vx = 0.30;
  double vy = 0.10;
  double yaw = 0.30;
  double acceleration_xy = 0.60;
  double acceleration_yaw = 0.80;
  std::optional<double> vx_reverse;
  std::optional<double> acceleration_x_reverse;

  double reverseSpeedLimit() const { return vx_reverse.value_or(vx); }
};

inline VelocityCommand ClampVelocity(const VelocityCommand& input, const VelocityLimits& limits) {
  VelocityCommand output = input;
  output.vx = std::clamp(output.vx, -limits.reverseSpeedLimit(), limits.vx);
  output.vy = std::clamp(output.vy, -limits.vy, limits.vy);
  output.yaw = std::clamp(output.yaw, -limits.yaw, limits.yaw);
  return output;
}

inline double LegacyJoyLateralToRep103(double lateral, bool legacy_y_right) {
  return legacy_y_right ? -lateral : lateral;
}

inline std::size_t TrotModeAtTime(
    double time_seconds, double period_seconds, double double_support_s = 0.0) {
  if (!std::isfinite(time_seconds) || !std::isfinite(period_seconds) ||
      !std::isfinite(double_support_s) || double_support_s < 0.0 ||
      period_seconds <= 2.0 * double_support_s) {
    throw std::invalid_argument("Invalid Trot time, period or overlap");
  }
  double phase = std::fmod(time_seconds, period_seconds);
  if (phase < 0.0) {
    phase += period_seconds;
  }
  const double half = 0.5 * period_seconds;
  if (phase < half) return phase < half - double_support_s ? kTrotFrRlMode : kStanceMode;
  return phase < period_seconds - double_support_s ? kTrotFlRrMode : kStanceMode;
}

inline std::size_t TrotModeAtTime(double time_seconds) {
  return TrotModeAtTime(time_seconds, kTrotPeriodSeconds, kTrotDoubleSupportSeconds);
}

inline bool IsTrotMode(std::size_t mode) {
  return mode == kTrotFrRlMode || mode == kTrotFlRrMode;
}

struct TrotContactSchedule {
  std::vector<double> times;
  std::vector<std::size_t> modes;
};

// Called by the solver's synchronized gait module, never by the motor loop.
// Full-stance intervals provide planned load-transfer overlap, not measured contact.
inline TrotContactSchedule MakeTrotContactSchedule(
    double period, double double_support, std::size_t first_diagonal) {
  if (!std::isfinite(period) || !std::isfinite(double_support) || period <= 0.0 ||
      double_support < 0.0 || 0.5 * period - double_support < 0.05 ||
      !IsTrotMode(first_diagonal)) {
    throw std::invalid_argument("invalid Trot period, overlap or diagonal");
  }
  const auto second = first_diagonal == kTrotFrRlMode ? kTrotFlRrMode : kTrotFrRlMode;
  if (double_support == 0.0) {
    return {{0.0, 0.5 * period, period}, {first_diagonal, second}};
  }
  return {{0.0, 0.5 * period - double_support, 0.5 * period,
           period - double_support, period},
          {first_diagonal, kStanceMode, second, kStanceMode}};
}

struct TrotCommandThresholds {
  double entry_speed_m_s = 0.02;
  double exit_speed_m_s = 0.01;
  double entry_yaw_rate_rad_s = 0.05;
  double exit_yaw_rate_rad_s = 0.025;

  bool valid() const {
    return std::isfinite(entry_speed_m_s) && std::isfinite(exit_speed_m_s) &&
        std::isfinite(entry_yaw_rate_rad_s) && std::isfinite(exit_yaw_rate_rad_s) &&
        exit_speed_m_s > 0.0 && exit_speed_m_s < entry_speed_m_s &&
        exit_yaw_rate_rad_s > 0.0 && exit_yaw_rate_rad_s < entry_yaw_rate_rad_s;
  }
};

// The command has already been clamped and slew limited. Each planar axis is
// checked in m/s and yaw in rad/s before the separate dwell and policy gates.
inline bool ExceedsTrotEntryThreshold(
    const VelocityCommand& command, const TrotCommandThresholds& thresholds = {}) {
  return std::abs(command.vx) > thresholds.entry_speed_m_s ||
         std::abs(command.vy) > thresholds.entry_speed_m_s ||
         std::abs(command.yaw) > thresholds.entry_yaw_rate_rad_s;
}

inline bool IsBelowTrotExitThreshold(
    const VelocityCommand& command, const TrotCommandThresholds& thresholds = {}) {
  return std::abs(command.vx) < thresholds.exit_speed_m_s &&
         std::abs(command.vy) < thresholds.exit_speed_m_s &&
         std::abs(command.yaw) < thresholds.exit_yaw_rate_rad_s;
}

inline double Slew(double current, double target, double max_rate, double dt) {
  const double delta = std::clamp(target - current, -max_rate * dt, max_rate * dt);
  return current + delta;
}

inline double SlewLongitudinalVelocity(double current, double target, double acceleration,
                                       double reverse_acceleration, double dt) {
  if (reverse_acceleration == acceleration || target >= std::min(current, 0.0)) {
    return Slew(current, target, acceleration, dt);
  }
  if (current > 0.0) {
    if (acceleration == 0.0) return current;
    const double stop_time = current / acceleration;
    if (dt <= stop_time) return Slew(current, 0.0, acceleration, dt);
    return Slew(0.0, target, reverse_acceleration, dt - stop_time);
  }
  return Slew(current, target, reverse_acceleration, dt);
}

inline VelocityCommand SlewVelocity(
    const VelocityCommand& current, const VelocityCommand& target,
    const VelocityLimits& limits, double dt) {
  VelocityCommand output = target;
  output.vx = SlewLongitudinalVelocity(current.vx, target.vx, limits.acceleration_xy,
      limits.acceleration_x_reverse.value_or(limits.acceleration_xy), dt);
  output.vy = Slew(current.vy, target.vy, limits.acceleration_xy, dt);
  output.yaw = Slew(current.yaw, target.yaw, limits.acceleration_yaw, dt);
  return output;
}

// 关节输出侧、URDF 正方向下的反馈：rad、rad/s、N·m、°C。
// valid 使用 double 以适配 ros2_control 状态接口，>=0.5 视为有效。
struct JointSample {
  // Acquisition metadata. Simulation uses the synchronous physics update;
  // real hardware must provide its own timestamp rather than the read time.
  double stamp_seconds = 0.0;
  bool stamp_valid = false;
  std::array<double, kJointCount> position{};
  std::array<double, kJointCount> velocity{};
  std::array<double, kJointCount> effort{};
  std::array<double, kJointCount> temperature{};
  std::array<double, kJointCount> valid{};
};

// 关节输出侧混合控制：tau = effort + kp*(position-q) + kd*(velocity-dq)。
// effort 是前馈力矩；kp/kd 分别为 N·m/rad、N·m·s/rad。
struct HybridJointCommand {
  std::array<double, kJointCount> position{};
  std::array<double, kJointCount> velocity{};
  std::array<double, kJointCount> effort{};
  std::array<double, kJointCount> kp{};
  std::array<double, kJointCount> kd{};
};

// 四元数 WXYZ 表示机体系到世界系的旋转；角速度为机体系 rad/s，
// 加速度为机体系比力（m/s²，含重力响应）。时间戳与输入超时使用同一时钟。
struct ImuSample {
  std::array<double, 4> orientation_wxyz{1.0, 0.0, 0.0, 0.0};
  std::array<double, 3> angular_velocity{};
  std::array<double, 3> linear_acceleration{};
  double stamp_seconds = 0.0;
  bool valid = false;
};

inline bool FiniteImuSample(const ImuSample& sample) {
  double quaternion_norm_squared = 0.0;
  for (const double value : sample.orientation_wxyz) {
    if (!std::isfinite(value)) return false;
    quaternion_norm_squared += value * value;
  }
  for (const double value : sample.angular_velocity)
    if (!std::isfinite(value)) return false;
  for (const double value : sample.linear_acceleration)
    if (!std::isfinite(value)) return false;
  return std::isfinite(sample.stamp_seconds) &&
      std::isfinite(quaternion_norm_squared) && quaternion_norm_squared > 1e-12;
}

// OCS2 布局：state=[归一化质心动量(6), 基座 xyz/ZYX(6), 关节位置(12)]；
// input=[四足世界系接触力(12), 关节速度(12)]，关节部分采用模型顺序。
// sequence 仅在接收新策略时递增；generated_at_seconds 是接收时的 ROS 时间，
// 实际陈旧度由后端 steady_clock 计算，不能用两个时钟的数值相减。
struct PolicySample {
  // Stored primal contact input sampled at the same time as the feedback policy.
  std::array<double, 3 * kLegCount> nominal_contact_forces{};
  bool nominal_contact_forces_valid = false;
  std::size_t next_contact_mode = kStanceMode;
  double time_to_contact_change_s = std::numeric_limits<double>::infinity();
  // Same-primal next touchdown pose, in Pinocchio [xyz, ZYX, joints] order.
  std::array<double, 6 + kJointCount> touchdown_q{};
  double touchdown_time_s = 0.;
  std::array<double, kCentroidalStateDim> state{};
  std::array<double, kCentroidalInputDim> input{};
  std::uint64_t sequence = 0;
  std::size_t mode = kStanceMode;
  double observation_time = 0.0;
  double generated_at_seconds = 0.0;
  double solve_time_ms = 0.0;
  bool valid = false;

  std::array<double, kLegCount> nominalContactNormalForces() const {
    if (!valid || !nominal_contact_forces_valid) return kUnrecordedContactNormalForce;
    return {nominal_contact_forces[2], nominal_contact_forces[5],
            nominal_contact_forces[8], nominal_contact_forces[11]};
  }

  std::array<double, kLegCount> evaluatedContactNormalForces() const {
    if (!valid) return kUnrecordedContactNormalForce;
    return {input[2], input[5], input[8], input[11]};
  }
};

// 接触掩码从高到低对应 FR、FL、RR、RL：15 为全支撑，9/6 为两组对角腿。
inline constexpr std::array<bool, kLegCount> ContactFlags(std::size_t mode) {
  return {
      static_cast<bool>(mode & 0x8U),
      static_cast<bool>(mode & 0x4U),
      static_cast<bool>(mode & 0x2U),
      static_cast<bool>(mode & 0x1U)};
}

}  // namespace custom_dog_control
