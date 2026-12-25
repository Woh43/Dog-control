#pragma once

#include <array>
#include <memory>
#include <ocs2_core/cost/StateCost.h>
#include <ocs2_oc/synchronized_module/ReferenceManagerInterface.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

// Horizontal goals in the level heading frame, in FR/FL/RR/RL order.
// Only the MPC worker publishes a new snapshot, between complete SQP solves.
using TouchdownTargets = std::array<Eigen::Vector2d, kLegCount>;

class TouchdownCost final : public ocs2::StateCost {
 public:
  TouchdownCost(const ocs2::PinocchioInterface& model,
                std::shared_ptr<const ocs2::ReferenceManagerInterface> manager,
                std::shared_ptr<const TouchdownTargets> targets, double weight);
  TouchdownCost* clone() const override { return new TouchdownCost(*this); }
  bool isActive(double time) const override;
  double getValue(double time, const ocs2::vector_t& state, const ocs2::TargetTrajectories&,
                  const ocs2::PreComputation&) const override;
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(
      double time, const ocs2::vector_t& state, const ocs2::TargetTrajectories&,
      const ocs2::PreComputation&) const override;

 private:
  std::size_t incoming(double time) const;
  double evaluate(double time, const ocs2::vector_t& state,
                  ocs2::ScalarFunctionQuadraticApproximation* approximation) const;
  // requestPreJump does not populate the normal running-cost kinematics.
  // Each SQP clone owns independent Pinocchio scratch data.
  mutable ocs2::PinocchioInterface pin_;
  std::shared_ptr<const ocs2::ReferenceManagerInterface> manager_;
  std::shared_ptr<const TouchdownTargets> targets_;
  std::array<std::size_t, kLegCount> frames_;
  double weight_;
};

}  // namespace custom_dog_control
