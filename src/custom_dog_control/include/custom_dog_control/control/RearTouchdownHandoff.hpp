#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/control/StanceJointReference.hpp"

namespace custom_dog_control {

// The rear leg identifies the incoming diagonal. Slots 3–5 optionally blend its front partner.
// Blend in a moving frame so ordinary stance motion is not delayed.
class RearTouchdownHandoff {
 public:
  void Reset() { previous_swing_ = active_leg_ = kLegCount; }

  bool BeginTick(std::size_t mode, bool shaped, double dt) {
    if (!IsTrotMode(mode) || !(dt > 0. && dt <= .010)) {
      Reset();
      return false;
    }
    const std::size_t supporting = ContactFlags(mode)[2] ? 2 : 3;
    if (previous_swing_ == supporting) {
      active_leg_ = supporting;
      elapsed_ = 0.;
    }
    previous_swing_ = shaped ? (supporting == 2 ? 3 : 2) : kLegCount;
    if (active_leg_ != supporting || elapsed_ + dt >= kDuration) {
      active_leg_ = kLegCount;
      return false;
    }
    first_ = elapsed_ == 0.;
    elapsed_ += dt;
    step_ = dt;
    return true;
  }

  std::size_t leg() const { return active_leg_; }

  StanceJointReference Blend(std::size_t j, StanceJointReference previous,
                             StanceJointReference policy, double lower, double upper,
                             double speed_limit) {
    auto& origin = origin_[j];
    if (first_) origin = previous;
    origin.position = std::clamp(origin.position + .5 * step_ * (origin.velocity + policy.velocity),
                                 lower, upper);
    origin.velocity = policy.velocity;
    const double u = elapsed_ / kDuration;
    const double blend = u*u*u*(10. + u*(-15. + 6.*u));
    const double slope = 30.*u*u*(1.-u)*(1.-u) / kDuration;
    const double error = policy.position - origin.position;
    const double position = std::clamp(origin.position + blend * error, lower, upper);
    const double speed = std::clamp(policy.velocity + slope * error, -speed_limit, speed_limit);
    return {position, (position == lower && speed < 0.) || (position == upper && speed > 0.) ? 0. : speed};
  }

 private:
  static constexpr double kDuration = .040;
  std::size_t previous_swing_ = kLegCount, active_leg_ = kLegCount;
  double elapsed_ = 0., step_ = 0.;
  bool first_ = false;
  std::array<StanceJointReference, 2 * kJointsPerLeg> origin_{};
};

}  // namespace custom_dog_control
