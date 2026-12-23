#pragma once

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "custom_dog_control/control/StanceContactTransfer.hpp"
#include "custom_dog_control/control/StanceHeightRecovery.hpp"
#include "custom_dog_control/control/StanceJointReference.hpp"
#include "custom_dog_control/control/StanceLoadBalance.hpp"

namespace custom_dog_control {

// Parking reference expressed in the measured floating-base frame convention.
// The Cartesian values are the FK of the joint references at that base pose
// and velocity, so the swing task can use them without the policy's base motion.
struct StopLandingLegReference {
  std::array<StanceJointReference, kJointsPerLeg> joints;
  Eigen::Vector3d world_position;
  Eigen::Vector3d world_velocity;
};

struct PlantedStanceReference {
  StanceHeightReference height;
  // RBD and joint commands carry the same bounded q/dq pair.
  Eigen::Matrix<double, 2 * (6 + kJointCount), 1> rbd;
  std::array<StanceJointReference, kJointCount> joints;
  StanceFeet feet_relative_to_com;
  bool support_quiet;
  double forward_acceleration = 0.;
};

class StopLandingReference {
 public:
  const char* lift_status = "inactive";
  StopLandingReference(const ocs2::PinocchioInterface& pinocchio,
                       const std::array<int, kJointCount>& model_joint_slots, bool soft_landing = false,
                       double rear_touchdown_backshift_m = 0.);

  void Reset() { anchors_ = {}; }

  std::array<std::optional<StopLandingLegReference>, kLegCount> Advance(
      const StanceContactTransferOutput& transfer,
      const Eigen::VectorXd& measured,
      const std::array<StanceJointReference, kJointCount>* previous,
      const std::array<double, kJointCount>& lower,
      const std::array<double, kJointCount>& upper,
      double dt, double entry_deceleration);

  // Shape the horizontal path and optional stop descent before shared WBC / motor limits.
  std::size_t ShapeSwing(const PolicySample& policy, const Eigen::VectorXd& measured,
      const std::array<double, kJointCount>& lower, const std::array<double, kJointCount>& upper,
      Eigen::VectorXd& reference, const StopSwingDescent& descent = {});
  void ResetSwing() { swing_mode_ = descent_mode_ = kStanceMode; }
  void ResetLift();
  std::optional<PlantedStanceReference> AdvanceLift(
      const StanceHeightReference& target, const Eigen::VectorXd& measured,
      const std::array<StanceJointReference, kJointCount>* previous,
      const std::array<double, kJointCount>& lower,
      const std::array<double, kJointCount>& upper, double dt);

 private:
  bool soft_landing_ = false;
  double rear_touchdown_backshift_m_ = 0.;
  Eigen::Vector2d rear_offset_xy_ = Eigen::Vector2d::Zero();
  bool landing_updated_ = false;
  std::array<Eigen::Vector2d, kLegCount> landing_shift_;
  double shift_used_m_ = 0.;
  std::size_t swing_mode_ = kStanceMode;
  std::size_t descent_mode_ = kStanceMode;
  std::array<double, kLegCount> descent_fade_{};
  double swing_start_s_ = 0., swing_end_s_ = 0.;
  std::array<Eigen::Vector2d, kLegCount> swing_start_xy_, swing_end_xy_;
  std::size_t lift_episode_ = 0;
  double support_acceleration_ = 0.;
  double shift_goal_m_ = 0.;
  double shift_rate_ = 0.;
  double shift_m_ = 0.;
  Eigen::Vector2d heading_ = Eigen::Vector2d::Zero();
  ocs2::PinocchioInterface pinocchio_;
  std::array<int, kJointCount> joint_indices_;
  std::array<std::size_t, kLegCount> frames_;
  std::array<std::optional<Eigen::Vector2d>, kLegCount> anchors_;
  std::optional<Eigen::Matrix<double, 6, 1>> lift_base_;
  std::array<Eigen::Vector3d, kLegCount> lift_anchors_;
  Eigen::Vector3d lift_rate_ = Eigen::Vector3d::Zero();  // z, pitch, roll
  double lift_quiet_s_ = 0.0;
  double lift_drift_s_ = 0.0;
  double tracking_stall_s_ = 0.;
  bool rejoining_ = false;
  bool replanned_ = false;
  Eigen::Vector2d lift_origin_ = Eigen::Vector2d::Zero();
};

}  // namespace custom_dog_control
