#pragma once

#include <algorithm>
#include <cmath>

namespace custom_dog_control {

// Early braking only. The independent safety monitor still latches the
// absolute attitude fault. World XY angular speed excludes rotation about Z.
class MotionAttitudeGuard {
 public:
  void Reset() { *this = {}; }
  bool active() const { return limited_; }
  bool stopping() const { return stopping_; }
  bool allowForwardFloor() const { return !bypass_floor_; }

  // During a transfer we can act on the force allocation before braking
  // thresholds are reached. This warning cannot admit a new contact.
  bool rebalanceTransfer(double roll, double pitch, double tilt_rate) const {
    const double tilt = std::max(std::abs(roll), std::abs(pitch));
    return active() || tilt >= .10 || (tilt >= .070 && std::abs(tilt_rate) >= .40);
  }

  void Update(double roll, double pitch, double tilt_rate, bool walking,
              bool quiet_stance, double dt) {
    if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(tilt_rate) ||
        !(dt > 0. && dt <= .020)) {
      warn_s_ = severe_s_ = calm_s_ = 0.;
      return;
    }
    const double tilt = std::max(std::abs(roll), std::abs(pitch));
    const double rate = std::abs(tilt_rate);
    const double step = std::min(.004, dt);
    const bool warning = tilt >= .140 || (tilt >= .070 && rate >= 1.6) || rate >= 2.4;
    const bool severe = tilt >= .244 || (tilt >= .140 && rate >= 2.2);
    warn_s_ = walking && warning ? std::min(.024, warn_s_ + step) : 0.;
    severe_s_ = walking && severe ? std::min(.020, severe_s_ + step) : 0.;
    stopping_ |= severe_s_ >= .020;
    limited_ |= stopping_ || warn_s_ >= .024;
    bypass_floor_ |= limited_;
    // After a hard brake only a stable, qualified stance may rearm.
    // A speed floor cannot re-enter mid-stride on the first calm sample.
    const bool calm = tilt <= .07 && rate <= .50 &&
        (quiet_stance || (walking && !stopping_));
    calm_s_ = calm ? std::min(.20, calm_s_ + step) : 0.;
    if (calm_s_ >= .20) {
      limited_ = stopping_ = false;
      if (quiet_stance) bypass_floor_ = false;
    }
  }

 private:
  bool limited_ = false, stopping_ = false, bypass_floor_ = false;
  double warn_s_ = 0., severe_s_ = 0., calm_s_ = 0.;
};

}  // namespace custom_dog_control
