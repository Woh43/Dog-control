#include "custom_dog_control/nmpc/StopLandingReference.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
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
    const std::array<int, kJointCount>& model_joint_slots, bool soft_landing,
    double rear_touchdown_backshift_m)
    : soft_landing_(soft_landing), rear_touchdown_backshift_m_(rear_touchdown_backshift_m),
      pinocchio_(pinocchio) {
  if (!std::isfinite(rear_touchdown_backshift_m_) || rear_touchdown_backshift_m_ < 0. ||
      rear_touchdown_backshift_m_ > .030) {
    throw std::invalid_argument("rear_touchdown_backshift_m must be in [0, 0.030]");
  }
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

void StopLandingReference::ConfigureNominalFeet(const std::array<double, kJointCount>& nominal) {
  Eigen::Matrix<double, kCoordinates, 1> q = Eigen::Matrix<double, kCoordinates, 1>::Zero();
  for (std::size_t i = 0; i < kJointCount; ++i) q(joint_indices_[i]) = nominal[i];
  if (!q.allFinite()) throw std::invalid_argument("invalid nominal joint positions");
  auto& data = pinocchio_.getData();
  pinocchio::framesForwardKinematics(pinocchio_.getModel(), data, q);
  for (std::size_t leg = 0; leg < kLegCount; ++leg)
    nominal_xy_[leg] = data.oMf[frames_[leg]].translation().head<2>();
  nominal_feet_ready_ = true;
  half_stance_s_ = 0.;
  ResetSwing();
}

void StopLandingReference::ConfigureRaibert(
    const std::array<double, kJointCount>& nominal, double stance_time_s) {
  if (!soft_landing_ || !std::isfinite(stance_time_s) || stance_time_s <= 0.)
    throw std::invalid_argument("Raibert placement requires soft landing and positive stance duration");
  ConfigureNominalFeet(nominal);
  half_stance_s_ = .5 * stance_time_s;
}

StopLandingReference::Footprint StopLandingReference::LandingTargets(
    const Eigen::Matrix<double, kCoordinates, 1>& touchdown,
    const Eigen::VectorXd& measured, const VelocityCommand& command) {
  Footprint targets;
  if (!nominal_swing_ && half_stance_s_ == 0.) {
    auto& data = pinocchio_.getData();
    pinocchio::framesForwardKinematics(pinocchio_.getModel(), data, touchdown);
    for (std::size_t leg = 0; leg < kLegCount; ++leg)
      targets[leg] = data.oMf[frames_[leg]].translation().head<2>();
    return targets;
  }

  // Touchdown base already contains the remaining swing travel. Project
  // only half a stance ahead. Overspeed plants ahead to brake. All offsets
  // use the horizontal heading frame, never the last foothold or policy leg.
  const Eigen::Rotation2Dd heading(touchdown(3));
  const Eigen::Vector2d speed = Eigen::Rotation2Dd(-measured(0)) * measured.segment<2>(kCoordinates + 3);
  // A parking swing aims at the configured foot in the predicted base
  // heading. Do not turn estimator drift into another Raibert stride.
  targets = nominal_swing_ ? nominal_xy_ : HeadingTargets(speed, measured(kCoordinates + 2), command);
  for (auto& target : targets) target = touchdown.head<2>() + heading * target;
  return targets;
}

StopLandingReference::Footprint StopLandingReference::HeadingTargets(
    const Eigen::Vector2d& speed, double yaw_rate, const VelocityCommand& command) const {
  Footprint targets;
  const Eigen::Vector2d request(command.vx, command.vy);
  constexpr double kFeedbackTime = .035;
  const Eigen::Vector2d advance = half_stance_s_ * speed + kFeedbackTime * (speed - request);
  const Eigen::Rotation2Dd turn(std::clamp(half_stance_s_ * yaw_rate +
      kFeedbackTime * (yaw_rate - command.yaw), -.30, .30));
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const auto& nominal = nominal_xy_[leg];
    Eigen::Vector2d offset = advance + turn * nominal - nominal;
    // Limit total translation plus yaw, including simultaneous side steps.
    offset.x() = std::clamp(offset.x(), -.10, .10);
    offset.y() = std::clamp(offset.y(), -.065, .065);
    targets[leg] = nominal + offset;
  }
  return targets;
}

// World-horizontal minimum-jerk interpolation. Latch the measured lift-off
// and the predicted landing from one policy. A new SQP solution in the same
// swing must not restart the clock. The legacy path fades back to the live policy.
std::size_t StopLandingReference::ShapeSwing(
    const PolicySample& policy, const Eigen::VectorXd& measured,
    const std::array<double, kJointCount>& lower, const std::array<double, kJointCount>& upper,
    Eigen::VectorXd& reference, const StopSwingDescent& descent, bool correct_lateral,
    const VelocityCommand& command, bool shape_motion_xy) {
  const double now = policy.observation_time;
  if (!policy.valid || !IsTrotMode(policy.mode) || !std::isfinite(now) ||
      measured.size() != 2 * kCoordinates || reference.size() != 2 * kCoordinates ||
      !measured.allFinite() || !reference.allFinite() ||
      (half_stance_s_ > 0. && !(std::isfinite(command.vx) && std::isfinite(command.vy) &&
                               std::isfinite(command.yaw)))) {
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
  if (swing_mode_ != policy.mode || !(remaining > 0. && remaining <= 1.)) swing_mode_ = kStanceMode;
  // Only start a nominal return on a newly scheduled parking step. Once
  // latched, finish it even if the operator resumes during this swing.
  const bool park = descent.nominal_step && nominal_feet_ready_;
  if ((shape_motion_xy || park) && swing_mode_ != policy.mode && remaining >= .05 && remaining <= 1.) {
    pose(measured);
    pinocchio::framesForwardKinematics(model, data, q);
    for (std::size_t leg = 0; leg < kLegCount; ++leg)
      swing_start_xy_[leg] = data.oMf[frames_[leg]].translation().head<2>();
    // Use the common displacement of both pairs, never a single splayed
    // hip. Latch once at lift-off, and leave intentional side steps alone.
    lateral_offset_.setZero();
    const Eigen::Vector2d left(-std::sin(q(3)), std::cos(q(3)));
    if (!park && half_stance_s_ == 0. && correct_lateral && !lower_swing && std::abs(measured(kCoordinates + 2)) < .45 &&
        std::abs(left.dot(measured.segment<2>(kCoordinates + 3))) < .12) {
      const Eigen::Vector2d com = pinocchio::centerOfMass(model, data, q, false).head<2>();
      const auto offset = [&](int i) {
        return left.dot(.5 * (swing_start_xy_[i] + swing_start_xy_[i+1]) - com);
      };
      const double front = offset(0), rear = offset(2);
      const double bias = .5 * (front + rear);
      if (front * rear > 0. && std::abs(bias) > .015)
        lateral_offset_ = -left * std::clamp(.4 * (bias - std::copysign(.015, bias)), -.010, .010);
    }
    q = Eigen::Map<const Vector>(policy.touchdown_q.data());
    if (!q.allFinite()) return 0;
    // Latch through the mid-swing refresh, including a cancelled stop.
    nominal_swing_ = park;
    swing_end_xy_ = LandingTargets(q, measured, command);
    // Latch the predicted touchdown yaw, not the world X axis or the
    // direction of travel. Keep the policy endpoint unbiased so that the
    // mid-swing refresh below cannot cancel or accumulate the rear offset.
    rear_offset_xy_ = -rear_touchdown_backshift_m_ * Eigen::Vector2d(std::cos(q(3)), std::sin(q(3)));
    landing_updated_ = false;
    for (auto& shift : landing_shift_) shift.setZero();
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
  // Finish travel before the nominal contact. A low swing foot can already
  // reach the support plane during the last 30 ms of a 200 ms swing.
  const double travel_fraction = soft_landing_ ? .85 : 1.;
  const double travel_phase = std::min(1., phase / travel_fraction);
  const double update_phase = soft_landing_ ? .50 : .70;
  const double tail = std::clamp((phase - update_phase) / .30, 0., 1.);
  const double correction = smooth(tail);
  const double correction_rate = derivative(tail) / (.30 * duration);
  if (soft_landing_ && shape_xy && phase >= update_phase && !landing_updated_) {
    // Refresh the predicted landing once. Following every new policy here
    // would reintroduce horizontal speed just before support. The endpoint
    // change is bounded to 12 mm and its quintic adds at most 0.4 m/s.
    q = Eigen::Map<const Vector>(policy.touchdown_q.data());
    if (!q.allFinite()) return 0;
    const auto refreshed = LandingTargets(q, measured, command);
    const double max_shift = std::min(.012, .4 * .30 * duration / 1.875);
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      const Eigen::Vector2d delta = refreshed[leg] - swing_end_xy_[leg];
      landing_shift_[leg] = delta * (max_shift / std::max(max_shift, delta.norm()));
    }
    landing_updated_ = true;
  }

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
    Eigen::Vector2d delta = swing_start_xy_[leg] + smooth(travel_phase) * step - goal[leg].head<2>();
    Eigen::Vector2d dv = derivative(travel_phase) / (travel_fraction * duration) * step - velocity[leg].head<2>();
    if (soft_landing_) {
      delta += correction * landing_shift_[leg];
      dv += correction_rate * landing_shift_[leg];
    }
    const double blend = soft_landing_ ? 1. : 1. - correction;
    const double blend_rate = soft_landing_ ? 0. : -correction_rate;
    // Keep the original 25 mm envelope for policy smoothing. Only the
    // rear swing leg (FR, FL, RR, RL) gets an additional quintic displacement.
    const auto limit = [](Eigen::Vector2d& offset, Eigen::Vector2d& rate, double radius) {
      const double norm = offset.norm();
      if (norm <= radius) return;
      rate = (radius / norm) * (rate - offset * (offset.dot(rate) / offset.squaredNorm()));
      offset *= radius / norm;
    };
    limit(delta, dv, .025);
    Eigen::Vector2d change = blend * dv + blend_rate * delta;
    delta *= blend;
    if (!nominal_swing_ && half_stance_s_ == 0. && leg >= 2 && rear_touchdown_backshift_m_ > 0.) {
      delta += smooth(travel_phase) * rear_offset_xy_;
      change += derivative(travel_phase) / (travel_fraction * duration) * rear_offset_xy_;
      limit(delta, change, std::max(.025, rear_touchdown_backshift_m_));
    }
    if (!lateral_offset_.isZero()) {
      delta += smooth(travel_phase) * lateral_offset_;
      change += derivative(travel_phase) / (travel_fraction * duration) * lateral_offset_;
      limit(delta, change, leg >= 2 ? std::max(.025, rear_touchdown_backshift_m_) : .025);
    }
    goal[leg].head<2>() += delta;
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
  support_acceleration_ = shift_rate_ = shift_goal_m_ = shift_m_ = 0.;
  lateral_shift_m_ = lateral_rate_ = 0.;
  heading_.setZero();
  lift_base_.reset();
  lift_rate_.setZero();
  lift_quiet_s_ = 0.0;
  lift_drift_s_ = 0.0;
  footprint_drift_s_ = footprint_clear_s_ = 0.;
  footprint_drift_ = false;
  tracking_stall_s_ = 0.;
  rejoining_ = replanned_ = false;
  lift_origin_.setZero();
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
  const bool parked = target.parked_four_support;
  if (lift_base_ && target.episode != lift_episode_) ResetLift();
  if ((!target.anchor_confirmed_support && !parked) || !std::isfinite(target.position_m) ||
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
  double tracking_error = 0.;
  if (previous) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const double error = std::abs((*previous)[i].position - q(joint_indices_[i]));
      tracking_error = std::max(tracking_error, error);
      if (!std::isfinite(error) || !std::isfinite((*previous)[i].velocity)) {
        ResetLift();
        return std::nullopt;
      }
    }
  }

  // Six inter-foot lengths are invariant to a common translation or
  // rotation of the odometry frame. Compare with the original footprint,
  // not the previous sample: a slow slide may never exceed a speed gate.
  double footprint_error = 0.;
  if (parked && lift_base_) {
    for (std::size_t i = 0; i < kLegCount; ++i) {
      for (std::size_t j = 0; j < i; ++j) {
        const double held = (lift_anchors_[i] - lift_anchors_[j]).norm();
        const double actual = (measured_feet[i] - measured_feet[j]).norm();
        footprint_error = std::max(footprint_error, std::abs(actual - held));
      }
    }
    footprint_drift_s_ = dt <= .012 && footprint_error >= .010
        ? std::min(.080, footprint_drift_s_ + step) : 0.;
    if (footprint_drift_s_ >= (footprint_error >= .020 ? .040 : .080)) footprint_drift_ = true;
    footprint_clear_s_ = dt <= .012 && quiet && footprint_error <= .006
        ? std::min(.200, footprint_clear_s_ + step) : 0.;
    if (footprint_clear_s_ >= .200) footprint_drift_ = false;
  }

  // A frozen q_des cannot clear its own tracking gate. Require a stationary,
  // geometrically valid parked pose before unwinding the old reference.
  // The dwell does not accrue across a delayed sample or lost support.
  // Preserve the existing one-time replan for a verified weak-front
  // collapse. Ordinary parked drift must never become a new IK target.
  const bool weak_sag = target.weak_front_support && target.position_m - q(2) >= .030;
  const bool can_rejoin = parked && target.allow_tracking_replan &&
      (weak_sag || (!footprint_drift_ && footprint_error < .010)) &&
      previous && quiet &&
      dt <= .012 && anchor_drift <= max_anchor_drift && tracking_error <= .24;
  const bool caught_up = !lift_base_ ||
      (std::abs((*lift_base_)(2) - q(2)) < .006 &&
       (lift_base_->tail<2>() - q.segment<2>(4)).cwiseAbs().maxCoeff() < .018);
  if (!can_rejoin || (tracking_error <= .10 && caught_up)) rejoining_ = false;
  tracking_stall_s_ = can_rejoin && tracking_error >= .16
      ? std::min(.080, tracking_stall_s_ + step) : 0.;
  if (!rejoining_ && tracking_stall_s_ >= .080) {
    const Eigen::Vector3d com = pinocchio::centerOfMass(model, data, q, false);
    rejoining_ = InsidePlantedSupport(measured_feet, com);
    if (rejoining_ && !replanned_) {
      // Register the stationary footprint once, never chase a moving foot.
      // Retain the output XY origin and the displacement already spent.
      // The new IK seed is still the last command, not measured joint angles.
      if (lift_base_ && anchor_drift > max_anchor_error) {
        lift_origin_ += lift_base_->head<2>() - q.head<2>();
        lift_base_->head<2>() = q.head<2>();
        lift_anchors_ = measured_feet;
        footprint_drift_ = false;
        footprint_drift_s_ = footprint_clear_s_ = 0.;
      }
      replanned_ = true;
    }
  }
  if (tracking_error > kMaxTrackingError && !rejoining_) {
    quiet = false;
    lift_status = "tracking";
  }
  lift_quiet_s_ = quiet ? std::min(min_quiet_s, lift_quiet_s_ + step) : 0.0;
  lift_drift_s_ = anchor_drift > max_anchor_drift ? lift_drift_s_ + step : 0.0;
  // A large tracking error pauses the parked IK motion. Dropping the
  // anchors here would teach the next quiet sample the displaced pose.
  if (lift_base_ && !parked && lift_drift_s_ >= min_quiet_s) {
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
      lateral_used_m_ = shift_used_m_ = 0.;
    }
    heading_ << std::cos(q(3)), std::sin(q(3));
    lift_rate_ << std::clamp(v(2), -max_lift_speed, max_lift_speed), 0., 0.;
  }

  const bool support_quiet = quiet && anchor_drift <= max_anchor_drift;
  // Keep the captured geometry as the goal, but do not wind up the
  // position servo against a loaded foot. Apply the same lead budget
  // as a rejoin, with bounded velocity and acceleration even during drift.
  // A front-support collapse has its own 0.16 rad / 80 ms dwell. Let
  // this one replan qualify before reducing the lead below its threshold.
  const bool pending_sag = weak_sag && !replanned_ && anchor_drift <= max_anchor_drift &&
      tracking_error <= .24;
  const bool yield_drift = footprint_drift_ && !pending_sag;
  const bool limit_lead = yield_drift || rejoining_;
  // Brake on the existing acceleration budget before the hard tracking pause.
  const double tracking_scale = target.parked_four_support && !rejoining_
      ? std::clamp((kMaxTrackingError - tracking_error) / (kMaxTrackingError - .08), 0., 1.) : 1.;
  const bool trial = target.parked_four_support && target.parked_recovery_trial;
  // Re-evaluate the measured geometry even if the lift began centered.
  // Subtract the outstanding reference lead. A stationary or slipping base
  // must not accumulate translation every time the goal is refreshed.
  const Eigen::Vector2d left(-heading_.y(), heading_.x());
  double lateral_distance = 0.;
  shift_goal_m_ = shift_m_;
  double support_target = 0.;
  if (target.recenter && support_quiet && !rejoining_ && !footprint_drift_) {
    const Eigen::Vector3d com = pinocchio::centerOfMass(model, data, q, false);
    if (InsidePlantedSupport(measured_feet, com)) {
      const double error = heading_.dot((center - com).head<2>()) - target.nominal_support_offset_m;
      const double lead = heading_.dot(lift_base_->head<2>() - q.head<2>());
      // An anchor can already be live when the front unloads. Help the
      // body catch up with its planted reference, without moving the feet
      // farther or pushing past the reference when odometry changes.
      if (target.parked_four_support && target.weak_front_support && error > (target.weak_front_leg ? .060 : .075)) {
        const double gain = target.weak_front_leg ? 30. : 20.;
        support_target = tracking_scale * std::min(.20, gain * std::clamp(lead, 0., .010));
      }
      if (target.lateral_recenter) {
        const double bias = left.dot((center - com).head<2>());
        const double ahead = left.dot(lift_base_->head<2>() - q.head<2>());
        const double budget = std::max(0., .030 - lateral_used_m_);
        const double direction = std::copysign(1., bias);
        lateral_distance = direction * std::max(0., std::min({budget, .010 - direction * ahead,
            std::abs(bias) - .005 - direction * ahead}));
      }
      const double remaining = std::max(0., (trial ? .060 : .030) - shift_used_m_);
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
  result.footprint_drift = footprint_drift_;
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
    // A damped Jacobian can leave nanometres of integration error on
    // the last braking step. Only allow this while stopping a drifted
    // pose, never during steady tracking or renewed motion.
    const bool braking = footprint_drift_ && !support_quiet &&
        (lift_rate_.squaredNorm() > 0. || shift_rate_ != 0. || lateral_rate_ != 0.);
    accepted_error[leg] = std::max(max_anchor_error, error + (braking ? 1e-7 : 1e-9));
  }
  // A tilted low stance near a joint limit may admit a simultaneous lift
  // and rotation although a fast vertical lift alone would drag that foot.
  // Interpolate the three pose coordinates at a common fraction per step.
  const auto preview = [&](bool raise, bool level, bool translate) {
    constexpr double max_accel = .10, max_lead = .010;
    const double max_speed = trial ? .040 : .020;
    double desired_shift_rate = 0.;
    if (translate && shift_goal_m_ != shift_m_) {
      const double sign = std::copysign(1., shift_goal_m_ - shift_m_);
      const double lead = sign * heading_.dot(lift_base_->head<2>() - measured.segment<2>(3));
      const double distance = std::min(sign * (shift_goal_m_ - shift_m_), max_lead - lead);
      desired_shift_rate = tracking_scale * sign * ApproachSpeed(distance, step, max_accel, max_speed);
    }
    const double shift_rate = shift_rate_ + std::clamp(desired_shift_rate - shift_rate_,
                                                       -max_accel * step, max_accel * step);
    const double desired_lateral = translate && lateral_distance != 0.
        ? tracking_scale * std::copysign(ApproachSpeed(std::abs(lateral_distance), step, max_accel, .025),
                                         lateral_distance) : 0.;
    const double lateral_rate = lateral_rate_ + std::clamp(desired_lateral - lateral_rate_,
                                                            -max_accel * step, max_accel * step);
    Eigen::Vector3d remaining = Eigen::Vector3d::Zero();
    // Keep the newly registered anchors fixed. Limit the renewed lead
    // until the body actually follows, even after leaving the rejoin phase.
    if (raise && target.anchor_confirmed_support) {
      const double goal = replanned_ ? std::min(target.position_m, measured(5) + .006) : target.position_m;
      remaining(0) = (rejoining_ ? measured(5) : goal) - previous_z;
    }
    if (level && target.anchor_confirmed_support) {
      remaining.tail<2>() = -previous_tilt;
      if (rejoining_) remaining.tail<2>() += measured.segment<2>(1);
      else if (replanned_) {
        for (int i = 0; i < 2; ++i)
          remaining(i + 1) += measured(1 + i) - std::clamp(measured(1 + i), -.018, .018);
      }
    }
    const double tilt_distance = remaining.tail<2>().cwiseAbs().maxCoeff();
    const double time_to_goal = std::max({max_lift_speed / max_lift_acceleration,
        tilt_distance > 0.001 ? (replanned_ && !rejoining_ ? .25 : .5) : 0.,
        std::abs(remaining(0)) / max_lift_speed,
        tilt_distance / max_tilt_speed});
    Eigen::Vector3d desired_rate = remaining / time_to_goal;
    const double lead_distance = max_tilt_lead - 2.0 * max_tilt_acceleration * step * step;
    for (int axis = 0; axis < 2; ++axis) {
      const double lead = previous_tilt(axis) - measured(1 + axis);
      desired_rate(1 + axis) = std::clamp(desired_rate(1 + axis),
          -ApproachSpeed(lead_distance + lead, step, max_tilt_acceleration, max_tilt_speed),
          ApproachSpeed(lead_distance - lead, step, max_tilt_acceleration, max_tilt_speed));
    }
    const Eigen::Vector3d change = tracking_scale * desired_rate - lift_rate_;
    const double ramp_time = std::max({step, std::abs(change(0)) / max_lift_acceleration,
        change.tail<2>().cwiseAbs().maxCoeff() / max_tilt_acceleration});
    const Eigen::Vector3d rate = lift_rate_ + (step / ramp_time) * change;
    const Eigen::Vector3d increment = (0.5 * step) * (lift_rate_ + rate);
    q.head<6>() = *lift_base_;
    q.head<2>() += heading_ * (.5 * step * (shift_rate_ + shift_rate));
    q.head<2>() += left * (.5 * step * (lateral_rate_ + lateral_rate));
    q(2) += increment(0);
    q.segment<2>(4) += increment.tail<2>();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      q(joint_indices_[i]) = seed[i].position;
    }
    v.setZero();
    v.head<2>() = heading_ * shift_rate + left * lateral_rate;
    v(2) = rate(0);
    v.segment<2>(4) = rate.tail<2>();
    std::array<bool, kLegCount> yielding{};
    // On a support pause the body still moves through its braking ramp.
    // Compensate that motion, without driving a displaced leg back to its anchor.
    const bool compensate = support_quiet || (parked && v.head<6>().squaredNorm() > 0.);
    if (compensate) {
      pinocchio::computeJointJacobians(model, data, q);
      pinocchio::updateFramePlacements(model, data);
    }
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      Eigen::Vector3d desired_dq = Eigen::Vector3d::Zero();
      if (compensate) {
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
            (support_quiet ? kPositionGain : 0.) * error - jacobian.topLeftCorner<3, 6>() * v.head<6>());
      }
      for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
        const std::size_t i = leg * kJointsPerLeg + j;
        const int index = joint_indices_[i];
        const auto& start = seed[i];
        // A stale pose can make IK unwind one joint while driving another
        // away from feedback. Reserve braking room on both sides of every
        // measured joint during the rejoin, without clipping the seed.
        const double angle = measured(index);
        const double lo = limit_lead ? std::max(lower[i], angle - .15) : lower[i];
        const double hi = limit_lead ? std::min(upper[i], angle + .15) : upper[i];
        const double speed = limit_lead ? .8 : kMaxJointSpeed;
        if (yield_drift) {
          const double lag = angle - start.position;
          const double excess = std::abs(lag) - .15;
          if (excess > 0.) {
            desired_dq(j) = std::copysign(ApproachSpeed(excess, step, kMaxJointAcceleration, speed), lag);
            yielding[leg] = true;
          }
          // Include the bounded braking tail after the error clears.
          yielding[leg] |= start.velocity * lag > 0. && std::abs(lag) > .12;
        }
        const double desired_velocity = std::clamp(desired_dq(j),
            -ApproachSpeed(start.position - lo, step, kMaxJointAcceleration, speed),
            ApproachSpeed(hi - start.position, step, kMaxJointAcceleration, speed));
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
      // A yielding leg may temporarily leave the footprint, but it
      // never changes its anchor or the tolerance of the other legs.
      if (!std::isfinite(error) || (!yielding[leg] && error > accepted_error[leg])) return false;
    }
    return InsidePlantedSupport(lift_anchors_, pinocchio::centerOfMass(
        model, data, pinocchio::POSITION, false));
  };

  if (support_quiet) {
    lift_status = rejoining_ ? "rejoining" :
        target.anchor_confirmed_support ? "tracking_lift" : "footprint_hold";
  }
  if (footprint_drift_) lift_status = yield_drift && tracking_error > .15 ? "footprint_yield" : "footprint_drift";
  else if (parked && footprint_error >= .010) lift_status = "footprint_warning";
  else if (parked && anchor_drift > max_anchor_drift) lift_status = "footprint_paused";
  if (!preview(support_quiet, support_quiet, support_quiet) &&
      !(support_quiet && (shift_goal_m_ != shift_m_ || lateral_distance != 0.) && preview(true, true, false))) {
    lift_status = "limited";
    // Let leveling proceed while braking the lift if geometry allows.
    if (!(support_quiet && preview(false, true, false)) && !preview(false, false, false)) {
      lift_status = "ik_or_support_infeasible";
      // The ordinary stance smoother brakes from the previous q/dq.
      // Retry the same parked geometry rather than capturing a slipped foot.
      if (!parked) ResetLift();
      return std::nullopt;
    }
    result.support_quiet = false;
  }
  support_acceleration_ = result.support_quiet ?
      support_acceleration_ + std::clamp(support_target - support_acceleration_, -step, step) : 0.;
  result.forward_acceleration = support_acceleration_;
  const double shift_increment = heading_.dot(q.head<2>() - lift_base_->head<2>());
  shift_used_m_ += std::abs(shift_increment);
  shift_m_ += shift_increment;
  shift_rate_ = heading_.dot(v.head<2>());
  const double lateral_increment = left.dot(q.head<2>() - lift_base_->head<2>());
  lateral_used_m_ += std::abs(lateral_increment);
  lateral_shift_m_ += lateral_increment;
  lateral_rate_ = left.dot(v.head<2>());
  *lift_base_ = q.head<6>();
  lift_rate_ << v(2), v(4), v(5);
  result.height = {q(2), v(2), 0.0, target.anchor_confirmed_support, target.recenter, shift_m_, target.episode,
                   target.nominal_support_offset_m, target.parked_four_support, trial,
                   target.weak_front_support, target.weak_front_leg, target.allow_tracking_replan};

  result.height.lateral_recenter = target.lateral_recenter;
  result.height.lateral_shift_m = lateral_shift_m_;
  result.rbd.head<3>() = q.segment<3>(3);
  result.rbd.segment<3>(3) = q.head<3>();
  result.rbd.segment<2>(3) += lift_origin_;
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
