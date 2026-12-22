#include "custom_dog_control/nmpc/StopLandingReference.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

namespace custom_dog_control {
namespace {

constexpr int kCoordinates = 6 + kJointCount;
constexpr double kPositionGain = 12.0;          // 1/s
constexpr double kJacobianDamping = 0.03;       // m/rad
constexpr double kMaxHorizontalSpeed = 0.10;    // m/s
constexpr double kMinVerticalSpeedLimit = 0.04; // m/s
constexpr double kMaxTrackingError = 0.18;      // rad
constexpr double kMaxJointSpeed = 2.0;           // rad/s
constexpr double kMaxJointAcceleration = 40.0;  // rad/s²
constexpr double kMaxReferenceStep = 0.004;     // s

double ApproachSpeed(double distance, double step, double acceleration = kMaxJointAcceleration,
                     double max_speed = kMaxJointSpeed) {
  // Reserve one reference step and the subsequent braking distance.
  const double dv = acceleration * step;
  return std::min(max_speed, std::sqrt(dv * dv + 2.0 * acceleration * std::max(0.0, distance)) - dv);
}

bool InsidePlantedSupport(const std::array<Eigen::Vector3d, kLegCount>& feet,
                          const Eigen::Vector3d& com) {
  // FR, FL, RL, RR keep the edges in counterclockwise order.
  constexpr std::array<std::size_t, kLegCount> perimeter{0, 1, 3, 2};
  for (std::size_t i = 0; i < perimeter.size(); ++i) {
    const auto& start = feet[perimeter[i]];
    const Eigen::Vector2d edge =
        (feet[perimeter[(i + 1) % perimeter.size()]] - start).head<2>();
    const Eigen::Vector2d relative = (com - start).head<2>();
    const double cross = edge.x() * relative.y() - edge.y() * relative.x();
    if (!(edge.norm() >= 0.03 && cross >= 0.01 * edge.norm())) return false;
  }
  return true;
}

}  // namespace

StopLandingReference::StopLandingReference(
    const ocs2::PinocchioInterface& pinocchio,
    const std::array<int, kJointCount>& model_joint_slots)
    : pinocchio_(pinocchio) {
  for (std::size_t i = 0; i < kJointCount; ++i) {
    joint_indices_[i] = 6 + model_joint_slots[i];
  }
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    frames_[leg] = pinocchio_.getModel().getFrameId(std::string(kFootFrameNames[leg]));
  }
}

std::array<std::optional<StopLandingLegReference>, kLegCount> StopLandingReference::Advance(
    const StanceContactTransferOutput& transfer,
    const Eigen::VectorXd& measured,
    const std::array<StanceJointReference, kJointCount>* previous,
    const std::array<double, kJointCount>& lower,
    const std::array<double, kJointCount>& upper,
    double dt, double entry_deceleration) {
  std::array<std::optional<StopLandingLegReference>, kLegCount> result{};
  if (!transfer.active) {
    Reset();
    return result;
  }
  // Renew the budget only during an actual stop transfer. A short policy
  // interruption or a rejected WBC solve can also reset the lift anchor.
  shift_used_m_ = 0.;
  const auto original_support = ContactFlags(transfer.previous_contact_mode);
  bool needs_anchor = false;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (original_support[leg]) continue;
    if (transfer.landing_vertical_reference[leg] || anchors_[leg]) result[leg].emplace();
    needs_anchor |= result[leg].has_value() && !anchors_[leg];
  }
  if (std::none_of(result.begin(), result.end(), [](const auto& leg) { return leg.has_value(); })) {
    return result;
  }

  const double step = std::min(dt, kMaxReferenceStep);
  const auto& model = pinocchio_.getModel();
  auto& data = pinocchio_.getData();
  Eigen::Matrix<double, kCoordinates, 1> q, v;
  q.head<3>() = measured.segment<3>(3);
  q.segment<3>(3) = measured.head<3>();
  q.tail<kJointCount>() = measured.segment<kJointCount>(6);
  v.head<3>() = measured.segment<3>(kCoordinates + 3);
  v.segment<3>(3) = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(
      q.segment<3>(3), measured.segment<3>(kCoordinates));
  v.tail<kJointCount>().setZero();

  if (needs_anchor) {
    pinocchio::framesForwardKinematics(model, data, q);
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (result[leg] && !anchors_[leg]) {
        anchors_[leg] = data.oMf[frames_[leg]].translation().head<2>();
      }
    }
  }
  std::array<double, kJointCount> min_q{}, max_q{};
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (!result[leg]) continue;
    for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
      const std::size_t i = leg * kJointsPerLeg + j;
      const int slot = joint_indices_[i];
      const double center = std::clamp(q(slot), lower[i], upper[i]);
      min_q[i] = std::max(lower[i], center - kMaxTrackingError);
      max_q[i] = std::min(upper[i], center + kMaxTrackingError);
      const auto seed = previous ? (*previous)[i] : StanceJointReference{center, 0.0};
      q(slot) = std::clamp(seed.position, min_q[i], max_q[i]);
      result[leg]->joints[j] = {q(slot), seed.velocity};
    }
  }

  pinocchio::computeJointJacobians(model, data, q);
  pinocchio::updateFramePlacements(model, data);
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (!result[leg]) continue;
    Eigen::Vector3d target_joint_velocity = Eigen::Vector3d::Zero();
    if (const auto& target = transfer.landing_vertical_reference[leg]) {
      const Eigen::Vector3d target_position(
          anchors_[leg]->x(), anchors_[leg]->y(), q(2) + target->first);
      Eigen::Vector3d target_velocity = kPositionGain *
          (target_position - data.oMf[frames_[leg]].translation());
      const double xy_speed = target_velocity.head<2>().norm();
      if (xy_speed > kMaxHorizontalSpeed) target_velocity.head<2>() *= kMaxHorizontalSpeed / xy_speed;
      // Use the requested descent speed as a cap, so the reference slows
      // as it reaches the landing height even if the foot is still lagging.
      const double z_speed_limit = std::clamp(
          std::abs(v(2) + target->second), kMinVerticalSpeedLimit, 0.22);
      target_velocity.z() = std::clamp(target_velocity.z(), -z_speed_limit, z_speed_limit);

      Eigen::Matrix<double, 6, kCoordinates> jacobian =
          Eigen::Matrix<double, 6, kCoordinates>::Zero();
      pinocchio::getFrameJacobian(model, data, frames_[leg], pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
      Eigen::Matrix3d leg_jacobian;
      for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
        leg_jacobian.col(j) = jacobian.col(joint_indices_[leg * kJointsPerLeg + j]).head<3>();
      }
      Eigen::Matrix3d regularized = leg_jacobian * leg_jacobian.transpose();
      regularized.diagonal().array() += kJacobianDamping * kJacobianDamping;
      target_joint_velocity = leg_jacobian.transpose() * regularized.ldlt().solve(
          target_velocity - jacobian.topLeftCorner<3, 6>() * v.head<6>());
    }
    // A foot at full load may precede the other foot. Brake its existing
    // reference in place until the common handoff to stance.
    for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
      const std::size_t i = leg * kJointsPerLeg + j;
      const int slot = joint_indices_[i];
      auto& reference = result[leg]->joints[j];
      const double target_velocity = std::clamp(target_joint_velocity(j),
          -ApproachSpeed(reference.position - min_q[i], step),
          ApproachSpeed(max_q[i] - reference.position, step));
      // A swing can enter parking faster than its speed limit. Brake from
      // the last command using the existing Trot slew rate to avoid a dq step.
      const double acceleration = std::abs(reference.velocity) > kMaxJointSpeed + 1e-10
          ? std::max(entry_deceleration, kMaxJointAcceleration) : kMaxJointAcceleration;
      const double delta_limit = acceleration * step;
      const double velocity = reference.velocity +
          std::clamp(target_velocity - reference.velocity, -delta_limit, delta_limit);
      q(slot) = std::clamp(reference.position + step * velocity, min_q[i], max_q[i]);
      v(slot) = (q(slot) - reference.position) / step;
      reference = {q(slot), v(slot)};
    }
  }

  pinocchio::forwardKinematics(model, data, q, v);
  pinocchio::updateFramePlacements(model, data);
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (!result[leg]) continue;
    result[leg]->world_position = data.oMf[frames_[leg]].translation();
    result[leg]->world_velocity = pinocchio::getFrameVelocity(
        model, data, frames_[leg], pinocchio::LOCAL_WORLD_ALIGNED).linear();
  }
  return result;
}

// World-horizontal minimum-jerk interpolation. Latch the measured lift-off
// and the predicted landing from one policy. A new SQP solution in the same
// swing must not restart the clock. Blend back to the live policy near contact.
std::size_t StopLandingReference::ShapeSwing(
    const PolicySample& policy, const Eigen::VectorXd& measured,
    const std::array<double, kJointCount>& lower, const std::array<double, kJointCount>& upper,
    Eigen::VectorXd& reference, const StopSwingDescent& descent) {
  const double now = policy.observation_time;
  if (!policy.valid || !IsTrotMode(policy.mode) || !std::isfinite(now) ||
      measured.size() != 2 * kCoordinates || reference.size() != 2 * kCoordinates ||
      !measured.allFinite() || !reference.allFinite()) {
    ResetSwing();
    return 0;
  }
  const auto& model = pinocchio_.getModel();
  auto& data = pinocchio_.getData();
  using Vector = Eigen::Matrix<double, kCoordinates, 1>;
  using Jacobian = Eigen::Matrix<double, 6, kCoordinates>;
  Vector q, v;
  const auto pose = [&](const Eigen::VectorXd& rbd) {
    q.head<3>() = rbd.segment<3>(3);
    q.segment<3>(3) = rbd.head<3>();
    q.tail<kJointCount>() = rbd.segment<kJointCount>(6);
  };
  const bool lower_swing = descent.mode == policy.mode && descent.depth_m > 0.;
  if (!lower_swing || descent_mode_ != policy.mode) {
    descent_fade_.fill(1.);
    descent_mode_ = lower_swing ? policy.mode : kStanceMode;
  }
  const double remaining = policy.touchdown_time_s - now;
  if (!(remaining > 0. && remaining <= 1.)) swing_mode_ = kStanceMode;
  if (swing_mode_ != policy.mode && remaining >= .05 && remaining <= 1.) {
    pose(measured);
    pinocchio::framesForwardKinematics(model, data, q);
    for (std::size_t leg = 0; leg < kLegCount; ++leg)
      swing_start_xy_[leg] = data.oMf[frames_[leg]].translation().head<2>();
    q = Eigen::Map<const Vector>(policy.touchdown_q.data());
    if (!q.allFinite()) return 0;
    pinocchio::framesForwardKinematics(model, data, q);
    for (std::size_t leg = 0; leg < kLegCount; ++leg)
      swing_end_xy_[leg] = data.oMf[frames_[leg]].translation().head<2>();
    swing_start_s_ = now;
    swing_end_s_ = policy.touchdown_time_s;
    swing_mode_ = policy.mode;
  }
  const bool shape_xy = swing_mode_ == policy.mode && now >= swing_start_s_ && now < swing_end_s_ &&
      std::abs(policy.touchdown_time_s - swing_end_s_) <= .015;
  if (!shape_xy && !lower_swing) return 0;

  const double duration = shape_xy ? swing_end_s_ - swing_start_s_ : 1.;
  const double phase = shape_xy ? (now - swing_start_s_) / duration : 0.;
  const auto smooth = [](double x) { return x*x*x*(10. + x*(-15. + 6.*x)); };
  const auto derivative = [](double x) { return 30.*x*x*(1.-x)*(1.-x); };
  const double tail = std::clamp((phase - .70) / .30, 0., 1.);
  const double blend = 1. - smooth(tail);
  const double blend_rate = -derivative(tail) / (.30 * duration);

  pose(reference);
  v.head<3>() = reference.segment<3>(kCoordinates + 3);
  v.segment<3>(3) = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(
      q.segment<3>(3), reference.segment<3>(kCoordinates));
  v.tail<kJointCount>() = reference.tail<kJointCount>();
  const auto contact = ContactFlags(policy.mode);
  std::array<Eigen::Vector3d, kLegCount> goal, velocity;
  pinocchio::forwardKinematics(model, data, q, v);
  pinocchio::updateFramePlacements(model, data);
  // Use the higher scheduled support as a conservative floor. Fade out
  // smoothly near it, including the derivative in the velocity reference.
  const auto a = contact[0] ? 0u : 1u, b = 3u - a;
  const auto anchor = data.oMf[frames_[a]].translation().z() >=
      data.oMf[frames_[b]].translation().z() ? frames_[a] : frames_[b];
  const double floor = data.oMf[anchor].translation().z();
  const double floor_rate = lower_swing ? pinocchio::getFrameVelocity(
      model, data, anchor, pinocchio::LOCAL_WORLD_ALIGNED).linear().z() : 0.;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (contact[leg]) continue;
    goal[leg] = data.oMf[frames_[leg]].translation();
    velocity[leg] = pinocchio::getFrameVelocity(
        model, data, frames_[leg], pinocchio::LOCAL_WORLD_ALIGNED).linear();
    if (lower_swing) {
      const double u = std::clamp((goal[leg].z() - floor - .002) / .030, 0., 1.);
      // A fresh policy may raise a near-ground foot again. Never re-arm
      // the descent correction or amplify that policy jump within this swing.
      const double factor = u * u * (3. - 2. * u);
      double rate = 0.;
      if (factor <= descent_fade_[leg]) {
        descent_fade_[leg] = factor;
        rate = 6. * u * (1. - u) * std::min(0., velocity[leg].z() - floor_rate) / .030;
      }
      goal[leg].z() -= descent_fade_[leg] * descent.depth_m;
      velocity[leg].z() -= descent_fade_[leg] * descent.speed_mps + rate * descent.depth_m;
    }
    if (!shape_xy) continue;
    const Eigen::Vector2d step = swing_end_xy_[leg] - swing_start_xy_[leg];
    const Eigen::Vector2d delta = swing_start_xy_[leg] + smooth(phase) * step - goal[leg].head<2>();
    const Eigen::Vector2d dv = derivative(phase) / duration * step - velocity[leg].head<2>();
    // Limit horizontal departure from the already feasible NMPC path.
    const double scale = .025 / std::max(.025, delta.norm());
    Eigen::Vector2d change = scale * (blend * dv + blend_rate * delta);
    if (scale < 1.) change -= scale * blend * delta * (delta.dot(dv) / delta.squaredNorm());
    goal[leg].head<2>() += scale * blend * delta;
    velocity[leg].head<2>() += change * (.8 / std::max(.8, change.norm()));
  }

  // Fixed-base leg IK. Two bounded Newton iterations, then obtain dq from
  // the Jacobian at the accepted pose. Leave the original leg on failure.
  std::size_t accepted = 0;
  for (int iteration = 0; iteration <= 2; ++iteration) {
    pinocchio::computeJointJacobians(model, data, q);
    pinocchio::updateFramePlacements(model, data);
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (contact[leg]) continue;
      Jacobian jac = Jacobian::Zero();
      pinocchio::getFrameJacobian(model, data, frames_[leg], pinocchio::LOCAL_WORLD_ALIGNED, jac);
      Eigen::Matrix3d J;
      for (int j = 0; j < 3; ++j) J.col(j) = jac.col(joint_indices_[3 * leg + j]).head<3>();
      const Eigen::Vector3d error = goal[leg] - data.oMf[frames_[leg]].translation();
      Eigen::Matrix3d normal = J * J.transpose();
      normal.diagonal().array() += .000025;
      if (iteration < 2) {
        const Eigen::Vector3d dq = J.transpose() * normal.ldlt().solve(error);
        for (int j = 0; j < 3; ++j) {
          const int index = joint_indices_[3 * leg + j];
          q(index) += std::clamp(dq(j), -.10, .10);
        }
        continue;
      }
      if (!(error.norm() <= .0005)) continue;
      const Eigen::Vector3d correction = J.transpose() * normal.ldlt().solve(
          velocity[leg] - jac.topRows<3>() * v);
      bool feasible = true;
      for (int j = 0; j < 3; ++j) {
        const auto i = 3 * leg + j;
        const int index = joint_indices_[i];
        feasible &= q(index) >= lower[i] && q(index) <= upper[i] &&
            std::abs(q(index) - reference(index)) <= kMaxTrackingError &&
            std::abs(v(index) + correction(j)) <= model.velocityLimit(index);
      }
      if (!feasible) continue;
      for (int j = 0; j < 3; ++j) {
        const int index = joint_indices_[3 * leg + j];
        reference(index) = q(index);
        reference(kCoordinates + index) = v(index) + correction(j);
      }
      ++accepted;
    }
  }
  return accepted;
}

void StopLandingReference::ResetLift() {
  // Losing the anchors must not renew the translation budget.
  shift_rate_ = shift_goal_m_ = shift_m_ = 0.;
  heading_.setZero();
  lift_base_.reset();
  lift_rate_.setZero();
  lift_quiet_s_ = 0.0;
  lift_drift_s_ = 0.0;
}

std::optional<PlantedStanceReference> StopLandingReference::AdvanceLift(
    const StanceHeightReference& target, const Eigen::VectorXd& measured,
    const std::array<StanceJointReference, kJointCount>* previous,
    const std::array<double, kJointCount>& lower,
    const std::array<double, kJointCount>& upper, double dt) {
  constexpr double min_quiet_s = 0.04;
  constexpr double max_lift_speed = 0.08;          // m/s
  constexpr double max_lift_acceleration = 0.60;   // m/s²
  constexpr double max_tilt_speed = 0.08;          // rad/s per axis
  constexpr double max_tilt_acceleration = 0.30;   // rad/s² per axis
  constexpr double max_tilt_lead = 0.04;           // rad ahead of measured attitude
  constexpr double max_anchor_drift = 0.05;        // m
  constexpr double max_anchor_error = 0.002;       // m
  constexpr double max_plane_residual = 0.015;     // m
  lift_status = "invalid_target";
  if (!target.anchor_confirmed_support || !std::isfinite(target.position_m) ||
      !std::isfinite(dt) || dt <= 0.0 || measured.size() != 2 * kCoordinates ||
      !measured.allFinite()) {
    ResetLift();
    return std::nullopt;
  }
  const double step = std::min(dt, kMaxReferenceStep);
  const auto& model = pinocchio_.getModel();
  auto& data = pinocchio_.getData();

  Eigen::Matrix<double, kCoordinates, 1> q, v;
  q.head<3>() = measured.segment<3>(3);
  q.segment<3>(3) = measured.head<3>();
  q.tail<kJointCount>() = measured.segment<kJointCount>(6);
  v.head<3>() = measured.segment<3>(kCoordinates + 3);
  v.segment<3>(3) = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(
      q.segment<3>(3), measured.segment<3>(kCoordinates));
  v.tail<kJointCount>() = measured.segment<kJointCount>(kCoordinates + 6);
  pinocchio::forwardKinematics(model, data, q, v);
  pinocchio::updateFramePlacements(model, data);

  std::array<Eigen::Vector3d, kLegCount> measured_feet;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  bool quiet = measured.segment<3>(kCoordinates).norm() <= 0.35 &&
               v.head<3>().norm() <= 0.12 &&
               measured.segment<2>(1).cwiseAbs().maxCoeff() <= 0.30;
  double anchor_drift = 0.0;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    measured_feet[leg] = data.oMf[frames_[leg]].translation();
    center += measured_feet[leg] / kLegCount;
    const double speed = pinocchio::getFrameVelocity(
        model, data, frames_[leg], pinocchio::LOCAL_WORLD_ALIGNED).linear().norm();
    quiet &= speed <= (lift_base_ ? 0.20 : 0.12);
    if (lift_base_) {
      anchor_drift = std::max(anchor_drift, (measured_feet[leg] - lift_anchors_[leg]).norm());
    }
  }
  // Plane qualification comes from encoder/IMU geometry after the transfer
  // has confirmed each foot. It is not a measurement of ground reaction.
  Eigen::Matrix<double, kLegCount, 2> plane_xy;
  Eigen::Matrix<double, kLegCount, 1> plane_z;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const Eigen::Vector3d centered = measured_feet[leg] - center;
    plane_xy.row(leg) = centered.head<2>().transpose();
    plane_z(leg) = centered.z();
  }
  const Eigen::Matrix2d plane_normal = plane_xy.transpose() * plane_xy;
  const Eigen::Vector2d slope =
      plane_normal.ldlt().solve(plane_xy.transpose() * plane_z);
  const bool plausible_plane = plane_normal.determinant() >= 0.0001 &&
      slope.norm() <= 0.20 &&
      (plane_xy * slope - plane_z).cwiseAbs().maxCoeff() <= max_plane_residual;
  lift_status = !plausible_plane ? "plane" : (!quiet ? "body_or_foot_speed" : "settling");
  quiet &= plausible_plane;
  if (previous) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (!(std::abs((*previous)[i].position - q(joint_indices_[i])) <= kMaxTrackingError)) {
        quiet = false;
        lift_status = "tracking";
      }
    }
  }

  lift_quiet_s_ = quiet ? std::min(min_quiet_s, lift_quiet_s_ + step) : 0.0;
  lift_drift_s_ = anchor_drift > max_anchor_drift ? lift_drift_s_ + step : 0.0;
  if (lift_base_ && lift_drift_s_ >= min_quiet_s) {
    lift_status = "drift";
    ResetLift();
    return std::nullopt;
  }
  if (!lift_base_) {
    if (lift_quiet_s_ < min_quiet_s) return std::nullopt;
    const Eigen::Vector3d com = pinocchio::centerOfMass(model, data, q, false);
    if (!InsidePlantedSupport(measured_feet, com)) { lift_status = "support_polygon"; return std::nullopt; }
    lift_base_ = q.head<6>();
    lift_anchors_ = measured_feet;
    if (target.episode != lift_episode_) {
      lift_episode_ = target.episode;
      shift_used_m_ = 0.;
    }
    if (target.recenter) heading_ << std::cos(q(3)), std::sin(q(3));
    lift_rate_ << std::clamp(v(2), -max_lift_speed, max_lift_speed), 0., 0.;
  }

  const bool support_quiet = quiet && anchor_drift <= max_anchor_drift;
  // Re-evaluate the measured geometry even if the lift began centered.
  // Subtract the outstanding reference lead. A stationary or slipping base
  // must not accumulate translation every time the goal is refreshed.
  shift_goal_m_ = shift_m_;
  if (target.recenter && support_quiet) {
    const Eigen::Vector3d com = pinocchio::centerOfMass(model, data, q, false);
    if (InsidePlantedSupport(measured_feet, com)) {
      const double error = heading_.dot((center - com).head<2>()) - target.nominal_support_offset_m;
      const double lead = heading_.dot(lift_base_->head<2>() - q.head<2>());
      const double remaining = std::max(0., .030 - shift_used_m_);
      const double correction = error - std::clamp(error, -.015, .015);
      // Brake in the dead band instead of reversing to chase tracking lag.
      const double goal = std::clamp(correction - lead, std::min(0., correction),
                                    std::max(0., correction));
      shift_goal_m_ += std::clamp(goal, -remaining, remaining);
    }
  }
  const double previous_z = (*lift_base_)(2);
  const Eigen::Vector2d previous_tilt = lift_base_->tail<2>();

  std::array<StanceJointReference, kJointCount> seed;
  PlantedStanceReference result;
  result.support_quiet = support_quiet;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const double measured_angle = q(joint_indices_[i]);
    seed[i] = previous ? (*previous)[i] :
        StanceJointReference{std::clamp(measured_angle, lower[i], upper[i]), 0.0};
    q(joint_indices_[i]) = seed[i].position;
  }
  // Check each candidate against this foot's own previous error. Compensating
  // a roll/pitch change requires the full floating-base Jacobian.
  q.head<6>() = *lift_base_;
  pinocchio::framesForwardKinematics(model, data, q);
  std::array<double, kLegCount> accepted_error;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const double error = (lift_anchors_[leg] - data.oMf[frames_[leg]].translation()).norm();
    accepted_error[leg] = std::max(max_anchor_error, error + 1e-9);
  }
  // A tilted low stance near a joint limit may admit a simultaneous lift
  // and rotation although a fast vertical lift alone would drag that foot.
  // Interpolate the three pose coordinates at a common fraction per step.
  const auto preview = [&](bool raise, bool level, bool translate) {
    constexpr double max_speed = .020, max_accel = .10, max_lead = .010;
    double desired_shift_rate = 0.;
    if (translate && shift_goal_m_ != shift_m_) {
      const double sign = std::copysign(1., shift_goal_m_ - shift_m_);
      const double lead = sign * heading_.dot(lift_base_->head<2>() - measured.segment<2>(3));
      const double distance = std::min(sign * (shift_goal_m_ - shift_m_), max_lead - lead);
      desired_shift_rate = sign * ApproachSpeed(distance, step, max_accel, max_speed);
    }
    const double shift_rate = shift_rate_ + std::clamp(desired_shift_rate - shift_rate_,
                                                       -max_accel * step, max_accel * step);
    Eigen::Vector3d remaining = Eigen::Vector3d::Zero();
    if (raise) remaining(0) = target.position_m - previous_z;
    if (level) remaining.tail<2>() = -previous_tilt;
    const double tilt_distance = remaining.tail<2>().cwiseAbs().maxCoeff();
    const double time_to_goal = std::max({max_lift_speed / max_lift_acceleration,
        tilt_distance > 0.001 ? 0.5 : 0.0, std::abs(remaining(0)) / max_lift_speed,
        tilt_distance / max_tilt_speed});
    Eigen::Vector3d desired_rate = remaining / time_to_goal;
    const double lead_distance = max_tilt_lead - 2.0 * max_tilt_acceleration * step * step;
    for (int axis = 0; axis < 2; ++axis) {
      const double lead = previous_tilt(axis) - measured(1 + axis);
      desired_rate(1 + axis) = std::clamp(desired_rate(1 + axis),
          -ApproachSpeed(lead_distance + lead, step, max_tilt_acceleration, max_tilt_speed),
          ApproachSpeed(lead_distance - lead, step, max_tilt_acceleration, max_tilt_speed));
    }
    const Eigen::Vector3d change = desired_rate - lift_rate_;
    const double ramp_time = std::max({step, std::abs(change(0)) / max_lift_acceleration,
        change.tail<2>().cwiseAbs().maxCoeff() / max_tilt_acceleration});
    const Eigen::Vector3d rate = lift_rate_ + (step / ramp_time) * change;
    const Eigen::Vector3d increment = (0.5 * step) * (lift_rate_ + rate);
    q.head<6>() = *lift_base_;
    q.head<2>() += heading_ * (.5 * step * (shift_rate_ + shift_rate));
    q(2) += increment(0);
    q.segment<2>(4) += increment.tail<2>();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      q(joint_indices_[i]) = seed[i].position;
    }
    v.setZero();
    v.head<2>() = heading_ * shift_rate;
    v(2) = rate(0);
    v.segment<2>(4) = rate.tail<2>();
    if (support_quiet) {
      pinocchio::computeJointJacobians(model, data, q);
      pinocchio::updateFramePlacements(model, data);
    }
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      Eigen::Vector3d desired_dq = Eigen::Vector3d::Zero();
      if (support_quiet) {
        Eigen::Matrix<double, 6, kCoordinates> jacobian =
            Eigen::Matrix<double, 6, kCoordinates>::Zero();
        pinocchio::getFrameJacobian(model, data, frames_[leg],
                                    pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
        Eigen::Matrix3d leg_jacobian;
        for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
          const int index = joint_indices_[leg * kJointsPerLeg + j];
          leg_jacobian.col(j) = jacobian.col(index).head<3>();
        }
        Eigen::Matrix3d regularized = leg_jacobian * leg_jacobian.transpose();
        regularized.diagonal().array() += kJacobianDamping * kJacobianDamping;
        const Eigen::Vector3d error = lift_anchors_[leg] - data.oMf[frames_[leg]].translation();
        // Compensate translation and leveling together, with yaw fixed.
        desired_dq = leg_jacobian.transpose() * regularized.ldlt().solve(
            kPositionGain * error - jacobian.topLeftCorner<3, 6>() * v.head<6>());
      }
      for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
        const std::size_t i = leg * kJointsPerLeg + j;
        const int index = joint_indices_[i];
        const auto& start = seed[i];
        const double desired_velocity = std::clamp(desired_dq(j),
            -ApproachSpeed(std::max(0.0, start.position - lower[i]), step),
            ApproachSpeed(std::max(0.0, upper[i] - start.position), step));
        const double velocity_step = kMaxJointAcceleration * step;
        const double velocity = start.velocity + std::clamp(
            desired_velocity - start.velocity, -velocity_step, velocity_step);
        const double position = start.position + 0.5 * step * (start.velocity + velocity);
        q(index) = std::clamp(position, lower[i], upper[i]);
        v(index) = q(index) == position ? velocity : 0.0;
        result.joints[i] = {q(index), v(index)};
      }
    }
    pinocchio::framesForwardKinematics(model, data, q);
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      const double error = (lift_anchors_[leg] - data.oMf[frames_[leg]].translation()).norm();
      if (!(error <= accepted_error[leg])) return false;
    }
    return InsidePlantedSupport(lift_anchors_, pinocchio::centerOfMass(
        model, data, pinocchio::POSITION, false));
  };

  if (support_quiet) lift_status = "tracking_lift";
  if (!preview(support_quiet, support_quiet, support_quiet) &&
      !(support_quiet && shift_goal_m_ != shift_m_ && preview(true, true, false))) {
    lift_status = "limited";
    // Let leveling proceed while braking the lift if geometry allows.
    if (!(support_quiet && preview(false, true, false)) && !preview(false, false, false)) {
      lift_status = "ik_or_support_infeasible";
      // The braking path is also infeasible. Relinquish the anchor; the
      // ordinary stance smoother continues from the previous joint q/dq.
      ResetLift();
      return std::nullopt;
    }
    result.support_quiet = false;
  }
  const double shift_increment = heading_.dot(q.head<2>() - lift_base_->head<2>());
  shift_used_m_ += std::abs(shift_increment);
  shift_m_ += shift_increment;
  shift_rate_ = heading_.dot(v.head<2>());
  *lift_base_ = q.head<6>();
  lift_rate_ << v(2), v(4), v(5);
  result.height = {q(2), v(2), 0.0, true, target.recenter, shift_m_, target.episode,
                   target.nominal_support_offset_m, target.parked_four_support};

  result.rbd.head<3>() = q.segment<3>(3);
  result.rbd.segment<3>(3) = q.head<3>();
  result.rbd.segment<kJointCount>(6) = q.tail<kJointCount>();
  result.rbd.segment<3>(kCoordinates) = ocs2::getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<double>(
      q.segment<3>(3), v.segment<3>(3));
  result.rbd.segment<3>(kCoordinates + 3) = v.head<3>();
  result.rbd.tail<kJointCount>() = v.tail<kJointCount>();
  const Eigen::Vector3d& com = data.com[0];  // From the accepted preview at this q.
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const Eigen::Vector3d delta = lift_anchors_[leg] - com;
    result.feet_relative_to_com[leg] = {delta.x(), delta.y(), delta.z()};
  }
  return result;
}

}  // namespace custom_dog_control
