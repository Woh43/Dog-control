#pragma once

#include <algorithm>
#include <cmath>

namespace custom_dog_control {

struct StanceJointReference {
  double position;
  double velocity;
};

// Advance a continuous position/velocity pair toward the current policy angle.
// Policy updates can move the goal without replacing the trajectory at once.
inline StanceJointReference AdvanceStanceJointReference(
    StanceJointReference previous, double goal, double lower, double upper, double dt) {
  constexpr double inverse_time_constant = 1.0 / 0.060;
  constexpr double velocity_limit = 2.0;     // rad/s
  constexpr double acceleration_limit = 40.0; // rad/s²
  const double scaled_step = inverse_time_constant * dt;
  const double unconstrained_velocity = std::exp(-scaled_step) *
      (previous.velocity +
       (inverse_time_constant * (goal - previous.position) - previous.velocity) * scaled_step);
  const double desired_velocity = std::clamp(unconstrained_velocity, -velocity_limit, velocity_limit);
  const double velocity_step = acceleration_limit * dt;
  const double velocity = previous.velocity +
      std::clamp(desired_velocity - previous.velocity, -velocity_step, velocity_step);
  const double position = previous.position + 0.5 * (previous.velocity + velocity) * dt;
  // A transition can inherit momentum from Trot; the joint limit takes priority.
  if (position <= lower) return {lower, std::max(0.0, velocity)};
  if (position >= upper) return {upper, std::min(0.0, velocity)};
  return {position, velocity};
}

}  // namespace custom_dog_control
