#pragma once

#include <array>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/control/ContactTypes.hpp"
#include "custom_dog_control/control/FootContactObserver.hpp"
#include "custom_dog_control/control/StanceContactTransfer.hpp"
#include "custom_dog_control/model/RobotModelConfig.hpp"

namespace custom_dog_control {

Eigen::Vector3d EulerZyxFromRotation(const Eigen::Matrix3d& rotation);

constexpr double kMaxImuOrientationPredictionSeconds = 0.02;

// 世界系采用 z 向上；位置/速度单位为 m、m/s，姿态按 yaw-pitch-roll 排列（rad）。
// 足端数组沿用 FR、FL、RR、RL 顺序；stamp_seconds 继承本次 IMU 时间戳。
struct EstimatedState {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_world = Eigen::Vector3d::Zero();
  Eigen::Vector3d euler_zyx = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular_velocity_world = Eigen::Vector3d::Zero();
  std::array<Eigen::Vector3d, kLegCount> foot_position_world{};
  FootVerticalKinematics foot_vertical;
  double stamp_seconds = 0.0;
  bool valid = false;
};

// 协方差的调节系数，直接用于构造 Q/R，并非传感器标准差。
// 摆动腿放大过程与测量协方差，减弱“足端静止且位于地面”的约束。
struct EstimatorNoise {
  double imu_position = 0.02;
  double imu_velocity = 0.02;
  double foot_process_position = 0.002;
  double foot_sensor_position = 0.005;
  double foot_sensor_velocity = 0.10;
  double foot_height = 0.01;
  double swing_covariance_scale = 100.0;
  // Optional confidence schedule for the planned_contacts overload only.
  // A new planned stance is treated like swing through delay, then smoothly
  // approaches stance covariance during ramp. These are not contact sensors.
  // Zero/zero preserves the original binary planned-contact behavior.
  double planned_contact_delay_s = 0.0;
  double planned_contact_ramp_s = 0.0;
  // Optional no-slip spherical-sole model on flat ground (world normal +z),
  // applied only to planned_contacts. Radius 0 preserves the point-foot model.
  // This predicts foot-center motion from kinematics, not measured sole force
  // or ground velocity. It does not change the configured foot-center height.
  double rolling_foot_radius_m = 0.0;
  // Always report contact evidence. This option only scales velocity noise.
  bool contact_velocity_weighting = false;
};

// 平地接触假设下的线性卡尔曼滤波器：估计基座平移和四足世界位置，
// 姿态来自 IMU，可选有界陀螺仪前推，不估计 IMU 偏置。持有独立的 Pinocchio 数据缓存，
// 由控制线程串行调用；构造前应通过 ModelValidator 校验模型布局。
class KinematicStateEstimator {
 public:
  KinematicStateEstimator(
      const ocs2::PinocchioInterface& interface,
      ocs2::CentroidalModelInfo info,
      EstimatorNoise noise = {},
      double flat_ground_foot_center_height_m = RobotModelConfig{}.foot_radius_m);

  // planned_contacts 是规划接触状态，不是触地传感器反馈。IMU 无效或
  // dt 不在 (0, 0.1] 秒时返回 valid=false；调用方仍需检查输出有效性。
  // 平地 z=0 时，URDF 球足中心位于球半径高度，不是地面接触点。
  // 可选 prediction_seconds 是当前控制时刻相对输入姿态的有界年龄，
  // 不等于积分步长 dt；默认 0 保留姿态零阶保持。仅姿态/FK 用角速度
  // 前推，比力仍用原始样本姿态旋转。输入时间戳不变，freshness 由调用方检查。
  // 非有限、负值或超过 20 ms 的前推请求返回无效状态且不推进滤波器。
  EstimatedState Update(
      const JointSample& joints,
      const ImuSample& imu,
      const std::array<bool, kLegCount>& planned_contacts,
      double dt,
      double prediction_seconds = 0.0,
      const std::array<double, kLegCount>* transfer_trust = nullptr);

  // Actual (or explicitly estimated) contact with independent height validity.
  // Unknown height is not zero; its observation row is removed.
  EstimatedState Update(const JointSample& joints, const ImuSample& imu,
                        const ContactSupport& support, double dt,
                        double prediction_seconds = 0.0);

  // Confidence used by the last valid planned_contacts update, not measured
  // contact probability. Explicit ContactSupport updates do not alter it.
  const std::array<double, kLegCount>& plannedContactTrust() const {
    return planned_contact_trust_;
  }

  void InvalidateContactEvidence() { contact_observer_.Invalidate(); }
  const FootContactObserver::Report& contactEvidence() const {
    return contact_observer_.report();
  }

  // Mean foot X minus CoM X for a level body. Compute once at configuration.
  double NominalSupportOffset(const std::array<double, kJointCount>& joints) const;

  // Reuse the most recent valid FK. Coordinates are relative to base translation.
  void PopulateSupportGeometry(FootVerticalKinematics& feet) const;

  // 清除滤波历史；下一次有效 Update 会用支撑腿运动学重新初始化高度。
  void Reset(double nominal_height_m);

 private:
  EstimatedState UpdateImpl(const JointSample& joints, const ImuSample& imu,
                            const ContactSupport& support, double dt,
                            double prediction_seconds, bool use_planned_trust,
                            const std::array<double, kLegCount>* transfer_trust = nullptr);
  void AdvancePlannedContactTrust(
      const std::array<bool, kLegCount>& planned_contacts, double dt);

  // x = [基座世界位置(3), 基座世界速度(3), 四足世界位置(12)]。
  // y = [基座相对足端位置(12), 四组基座速度(12), 四足高度(4)]。
  using StateVector = Eigen::Matrix<double, 18, 1>;
  using StateMatrix = Eigen::Matrix<double, 18, 18>;
  using ObservationVector = Eigen::Matrix<double, 28, 1>;
  using ObservationMatrix = Eigen::Matrix<double, 28, 18>;
  using ObservationCovariance = Eigen::Matrix<double, 28, 28>;

  ocs2::PinocchioInterface pinocchio_interface_;
  ocs2::CentroidalModelInfo info_;
  EstimatorNoise noise_;
  double flat_ground_foot_center_height_m_;
  std::array<std::size_t, kLegCount> knee_ids_{};
  FootContactObserver contact_observer_;
  std::array<int, kJointCount> model_joint_slots_{};

  StateVector state_ = StateVector::Zero();
  StateMatrix covariance_ = StateMatrix::Identity() * 100.0;
  ObservationMatrix observation_model_ = ObservationMatrix::Zero();
  bool initialized_ = false;
  bool planned_contact_history_initialized_ = false;
  std::array<bool, kLegCount> previous_planned_contacts_{};
  std::array<double, kLegCount> planned_contact_age_s_{};
  std::array<double, kLegCount> planned_contact_trust_{};
};

}  // namespace custom_dog_control
