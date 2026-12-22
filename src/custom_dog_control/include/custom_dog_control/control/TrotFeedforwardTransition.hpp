#pragma once

#include <array>
#include <cmath>

#include "custom_dog_control/control/JointCommandUtils.hpp"

namespace custom_dog_control {

// Only for direct diagonal exchanges. Keep the live q/dq and motor damping,
// and use one common interpolation fraction for both diagonals' feedforward.
// There is no additional planned contact or delay in the foot trajectory.
class TrotFeedforwardTransition {
 public:
  void Reset() {
    previous_mode_ = kStanceMode;
    remaining_s_ = 0.;
  }

  void Apply(std::size_t mode, double dt, double duration_s, const JointSample& measured,
             const std::array<double, kJointCount>& limits, HybridJointCommand& command) {
    if (!IsTrotMode(mode) || !(dt > 0. && dt < duration_s) || !std::isfinite(duration_s)) {
      Reset();
      return;
    }
    if (IsTrotMode(previous_mode_) && previous_mode_ != mode) remaining_s_ = duration_s;
    if (remaining_s_ > dt) {
      const double alpha = dt / remaining_s_;
      auto candidate = command;
      for (std::size_t i = 0; i < kJointCount; ++i) {
        candidate.effort[i] = previous_ff_[i] + alpha * (command.effort[i] - previous_ff_[i]);
        // Do not trade one leg's headroom for another's. On a violation
        // retain the original checked QP command and its normal output guards.
        if (!(std::abs(candidate.effort[i]) <= limits[i]) ||
            !(std::abs(EquivalentEffort(candidate, measured, i)) <= limits[i])) {
          Reset();
          return;
        }
      }
      command.effort = candidate.effort;
      remaining_s_ -= dt;
    } else {
      remaining_s_ = 0.;
    }
    previous_ff_ = command.effort;
    previous_mode_ = mode;
  }

 private:
  std::array<double, kJointCount> previous_ff_{};
  std::size_t previous_mode_ = kStanceMode;
  double remaining_s_ = 0.;
};

}  // namespace custom_dog_control
