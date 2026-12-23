#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "custom_dog_control/control/StanceContactTransfer.hpp"

namespace custom_dog_control {

// Capture each new confirmed stance. If the body retreats over planted
// feet, their relative positions advance by the same distance. Both signals
// come from the estimator and cannot establish ground contact on their own.
class StanceForeAftHold {
 public:
  void Reset() { *this = {}; }
  void Pause() { quiet_s_ = acceleration_ = 0.; }

  void Capture(const FootVerticalKinematics& feet, double x, double y, double yaw) {
    Reset();
    if (!feet.valid || !feet.horizontal_valid || !std::isfinite(yaw)) return;
    cos_ = std::cos(yaw);
    sin_ = std::sin(yaw);
    start_ = project(x, y);
    if (!std::isfinite(start_)) return;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      const auto& p = feet.horizontal_m[leg];
      feet_start_[leg] = project(p[0], p[1]);
      if (!std::isfinite(feet_start_[leg])) return;
    }
    captured_ = true;
  }

  void Update(const FootVerticalKinematics& feet, double x, double y, double yaw,
              bool quiet_support, double dt, bool parked = false, double center_error = 0.) {
    if (!captured_) return;
    const double retreat = start_ - project(x, y);
    if (!feet.valid || !feet.horizontal_valid || !(std::abs(retreat) <= .05) ||
        !(dt > 0. && dt <= .02) || !(std::cos(yaw) * cos_ + std::sin(yaw) * sin_ >= std::cos(.08))) {
      Reset();
      return;
    }
    // Estimator translation can accumulate more drift than the legs show.
    // Limit the correction to the advance shared by at least three feet.
    std::array<double, kLegCount> advance{};
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      const auto& p = feet.horizontal_m[leg];
      const double delta = project(p[0], p[1]) - feet_start_[leg];
      if (!std::isfinite(delta)) {
        Reset();
        return;
      }
      advance[leg] = retreat < 0. ? -delta : delta;
    }
    std::sort(advance.begin(), advance.end());
    double common = 0.;
    for (std::size_t i = 0; i + 2 < kLegCount; ++i) {
      if (advance[i + 2] - advance[i] <= .010) common = advance[i];
    }
    const double step = std::min(.004, dt);
    quiet_s_ = quiet_support ? std::min(.20, quiet_s_ + step) : 0.;
    double target = 0.;
    if (quiet_s_ >= .20 && common > 0.) {
      // 6 mm dead zone, at most 10 mm of additional position feedback.
      const double error = std::clamp(std::min(std::abs(retreat), common) - .006, 0., .010);
      // Never pull a recentering base back to a poor parking pose. Require
      // the independently computed feet-to-COM error to agree with drift.
      if (!parked || (std::isfinite(center_error) && center_error * retreat > 0.)) {
        target = std::copysign(parked ? 20. * std::min(error, std::abs(center_error)) : 30. * error, retreat);
      }
    }
    acceleration_ += std::clamp(target - acceleration_, -step, step);
  }

  double acceleration() const { return acceleration_; }

 private:
  double project(double x, double y) const { return cos_ * x + sin_ * y; }
  std::array<double, kLegCount> feet_start_{};
  double cos_ = 1., sin_ = 0., start_ = 0., quiet_s_ = 0., acceleration_ = 0.;
  bool captured_ = false;
};

}  // namespace custom_dog_control
