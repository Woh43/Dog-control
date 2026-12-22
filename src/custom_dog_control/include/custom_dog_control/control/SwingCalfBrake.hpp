#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "custom_dog_control/control/StanceJointReference.hpp"

namespace custom_dog_control {

// Called only for a swinging calf. Qualify using both the current drive state
// and the proposed reference, then integrate the accepted q/dq pair together.
class SwingCalfBrake {
 public:
  void Reset() { active_ = false; }

  std::optional<StanceJointReference> Advance(
      StanceJointReference previous, StanceJointReference target, double q, double dq,
      double brake_lower, double brake_upper, double command_lower, double command_upper,
      double max_speed, double max_acceleration, double dt) {
    constexpr double preview = 0.070;
    const bool extending = target.velocity > 0. && dq > 0. &&
        std::max(q + preview*dq, target.position + preview*target.velocity) >= brake_upper;
    const bool flexing = target.velocity < 0. && dq < 0. &&
        std::min(q + preview*dq, target.position + preview*target.velocity) <= brake_lower;
    if (!active_ && !extending && !flexing) return std::nullopt;

    // The next sample already lies on a reachable continuation of the policy.
    const double velocity_step = max_acceleration * dt;
    const double next_position = previous.position + .5 * dt * (previous.velocity + target.velocity);
    if (!extending && !flexing && std::abs(target.velocity - previous.velocity) <= velocity_step &&
        std::abs(target.position - next_position) <= .5 * velocity_step * dt) {
      Reset();
      return std::nullopt;
    }
    active_ = true;
    const double upper_speed = std::clamp(
        (brake_upper - std::max({q, previous.position, target.position})) / preview, 0., max_speed);
    const double lower_speed = -std::clamp(
        (std::min({q, previous.position, target.position}) - brake_lower) / preview, 0., max_speed);
    // Follow the policy position without turning an inward velocity back toward
    // the limit. The production acceleration bound handles a moving entry.
    // A fresh policy can move q back while still requesting outward dq. Brake
    // toward its position rather than integrating a full outward speed past it.
    const double arrival_velocity = 2. * (target.position - previous.position) / dt - previous.velocity;
    const double tracking_velocity = target.velocity == 0. ? (target.position - previous.position) / preview :
        std::clamp(arrival_velocity, -std::abs(target.velocity), std::abs(target.velocity));
    const double desired = std::clamp(tracking_velocity,
        target.velocity > 0. ? 0. : lower_speed, target.velocity < 0. ? 0. : upper_speed);
    const double velocity = previous.velocity + std::clamp(
        desired - previous.velocity, -velocity_step, velocity_step);
    const double position = previous.position + .5 * dt * (previous.velocity + velocity);
    if (position <= command_lower) return StanceJointReference{command_lower, std::max(0., velocity)};
    if (position >= command_upper) return StanceJointReference{command_upper, std::min(0., velocity)};
    return StanceJointReference{position, velocity};
  }

 private:
  bool active_ = false;
};

}  // namespace custom_dog_control
