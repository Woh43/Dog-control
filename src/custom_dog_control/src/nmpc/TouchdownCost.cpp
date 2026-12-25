#include "custom_dog_control/nmpc/TouchdownCost.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

namespace custom_dog_control {

TouchdownCost::TouchdownCost(const ocs2::PinocchioInterface& model,
                             std::shared_ptr<const ocs2::ReferenceManagerInterface> manager,
                             std::shared_ptr<const TouchdownTargets> targets, double weight)
    : pin_(model), manager_(std::move(manager)), targets_(std::move(targets)), weight_(weight) {
  if (!manager_ || !targets_ || !std::isfinite(weight) || weight < 0.)
    throw std::invalid_argument("invalid NMPC touchdown cost configuration");
  for (std::size_t i = 0; i < kLegCount; ++i) {
    frames_[i] = pin_.getModel().getFrameId(std::string(kFootFrameNames[i]));
    if (frames_[i] >= pin_.getModel().frames.size())
      throw std::invalid_argument("missing touchdown frame");
  }
}

std::size_t TouchdownCost::incoming(double time) const {
  const auto& schedule = manager_->getModeSchedule();
  if (schedule.modeSequence.size() != schedule.eventTimes.size() + 1 || !std::isfinite(time)) return 0;
  constexpr double tolerance = 1e-6;
  const auto event = std::lower_bound(schedule.eventTimes.begin(), schedule.eventTimes.end(), time - tolerance);
  if (event == schedule.eventTimes.end() || *event > time + tolerance) return 0;
  const auto index = event - schedule.eventTimes.begin();
  const auto before = schedule.modeSequence[index];
  const auto after = schedule.modeSequence[index + 1];
  if (!IsTrotMode(before) || !(IsTrotMode(after) || after == kStanceMode)) return 0;
  return after & ~before;
}

bool TouchdownCost::isActive(double time) const { return weight_ > 0. && incoming(time) != 0; }

double TouchdownCost::getValue(double time, const ocs2::vector_t& state,
                               const ocs2::TargetTrajectories&, const ocs2::PreComputation&) const {
  return evaluate(time, state, nullptr);
}

ocs2::ScalarFunctionQuadraticApproximation TouchdownCost::getQuadraticApproximation(
    double time, const ocs2::vector_t& state, const ocs2::TargetTrajectories&,
    const ocs2::PreComputation&) const {
  auto cost = ocs2::ScalarFunctionQuadraticApproximation::Zero(state.size());
  cost.f = evaluate(time, state, &cost);
  return cost;
}

double TouchdownCost::evaluate(double time, const ocs2::vector_t& state,
                               ocs2::ScalarFunctionQuadraticApproximation* approximation) const {
  const auto mask = incoming(time);
  if (!mask || weight_ == 0.) return 0.;
  const auto feet = ContactFlags(mask);
  const auto& model = pin_.getModel();
  auto& data = pin_.getData();
  // x = [normalized momentum, xyz, yaw, pitch, roll, model joints].
  // Remove translation and yaw exactly, retaining pitch/roll and their derivatives.
  constexpr int n = 2 + kJointCount;
  Eigen::Matrix<double, 6 + kJointCount, 1> q;
  q.head<4>().setZero();
  q.tail<n>() = state.tail<n>();
  if (approximation) {
    pinocchio::computeJointJacobians(model, data, q);
    pinocchio::updateFramePlacements(model, data);
  } else {
    pinocchio::framesForwardKinematics(model, data, q);
  }
  double value = 0.;
  // Prioritize lateral alignment while allowing the solver to adjust stride length.
  const Eigen::Vector2d weights(.5 * weight_, weight_);
  for (std::size_t i = 0; i < kLegCount; ++i) {
    if (!feet[i]) continue;
    const Eigen::Vector2d error = data.oMf[frames_[i]].translation().head<2>() - (*targets_)[i];
    value += .5 * error.dot(weights.asDiagonal() * error);
    if (!approximation) continue;
    Eigen::Matrix<double, 6, 6 + kJointCount> jacobian;
    jacobian.setZero();
    pinocchio::getFrameJacobian(model, data, frames_[i], pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
    const auto J = jacobian.topRightCorner<2, n>();
    approximation->dfdx.tail<n>().noalias() += J.transpose() * (weights.asDiagonal() * error);
    approximation->dfdxx.bottomRightCorner<n, n>().noalias() += J.transpose() * weights.asDiagonal() * J;
  }
  return value;
}

}  // namespace custom_dog_control
