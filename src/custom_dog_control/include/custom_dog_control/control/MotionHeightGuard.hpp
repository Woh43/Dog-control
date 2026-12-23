#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

// Detect lasting sag below the quiet stance preceding a bout of motion.
class MotionHeightGuard {
 public:
  // Only cap rotation. The original sag/stop timers run independently.
  bool turnLimited() const { return turn_limited_; }
  void ObserveTurn(double yaw, double height, double roll, double knee_clearance, bool walking, double dt,
                   double nominal_height_m = kDefaultNominalHeightM) {
    if (!walking || !std::isfinite(dt) || dt <= 0.) {
      turn_limited_ = false;
      turn_dwell_s_ = 0.;
      return;
    }
    // A reduction in submitted yaw due to this cap must not release it.
    const bool condition = turn_limited_
        ? height >= nominal_height_m - .010 && std::abs(roll) <= .045 && knee_clearance >= .105
        : std::abs(yaw) >= .60 &&
            (height <= nominal_height_m - .015 || std::abs(roll) >= .070 || knee_clearance <= .095);
    turn_dwell_s_ = condition ? turn_dwell_s_ + std::min(dt, .004) : 0.;
    if (turn_dwell_s_ + 1e-9 >= (turn_limited_ ? .20 : .024)) {
      turn_limited_ = !turn_limited_;
      turn_cap_ = std::abs(yaw);
      turn_dwell_s_ = 0.;
    }
  }

  // The NMPC target may be held for 50 ms. Integrate the cap at every
  // controller tick, and never override a smaller request or a stop.
  double LimitTurn(double requested, double braking, double dt) {
    if (!turn_limited_) return requested;
    turn_cap_ = std::max(.40, turn_cap_ - braking * std::min(dt, .004));
    return std::clamp(requested, -turn_cap_, turn_cap_);
  }

  bool active() const { return active_; }
  bool stopping() const { return stopping_; }
  std::optional<double> referenceHeight() const { return stance_height_m_; }
  bool BelowRecoveryHeight(double height_m) const {
    return stance_height_m_ && height_m < *stance_height_m_ - 0.01;
  }

  void ObserveStance(double height_m, bool quiet, double dt,
                     double nominal_height_m = kDefaultNominalHeightM) {
    if (!quiet || !std::isfinite(height_m) || !std::isfinite(dt) || dt <= 0.0) {
      if (stopping_) recovered_seconds_ = 0.0;
      return;
    }
    const double tick = std::min(dt, 0.004);
    if (stopping_) {
      ObserveRecovery(height_m, tick);
      return;
    }
    if (active_) return;
    // A high stance after assisted recovery must not set a rearm
    // threshold above the height the parked WBC is asked to reach.
    height_m = std::min(height_m, nominal_height_m);
    const double previous = stance_height_m_.value_or(height_m);
    stance_height_m_ = previous - std::expm1(-tick / 0.20) * (height_m - previous);
  }

  void Update(double height_m, bool walking, double dt) {
    if (stopping_) return;
    if (!walking || !stance_height_m_ || !std::isfinite(height_m) ||
        !std::isfinite(dt) || dt <= 0.0) {
      sag_seconds_ = slowdown_seconds_ = recovered_seconds_ = 0.0;
      return;
    }
    const double tick = std::min(dt, 0.004);
    // A brief deeper drop requests slowdown. Persistent sag can stop from the shallower depth.
    constexpr double slowdown_sag_m = 0.025;
    if (height_m <= *stance_height_m_ - kStopSagM) {
      sag_seconds_ += tick;
      slowdown_seconds_ = height_m <= *stance_height_m_ - slowdown_sag_m
          ? slowdown_seconds_ + tick : 0.0;
      stopping_ = sag_seconds_ + 1e-9 >= 0.28;
      active_ |= stopping_ || slowdown_seconds_ + 1e-9 >= 0.08;
      recovered_seconds_ = 0.0;
    } else {
      sag_seconds_ = slowdown_seconds_ = 0.0;
      if (active_) ObserveRecovery(height_m, tick);
    }
  }

  void BeginStoppedRecovery(double height_m) {
    if (active_ || (stance_height_m_ && height_m <= *stance_height_m_ - kStopSagM)) {
      active_ = stopping_ = true;
      recovered_seconds_ = 0.0;
    }
  }

  void Reset() { *this = {}; }

 private:
  static constexpr double kStopSagM = 0.020;

  void ObserveRecovery(double height_m, double tick) {
    if (BelowRecoveryHeight(height_m)) {
      recovered_seconds_ = 0.0;
      return;
    }
    recovered_seconds_ += tick;
    if (recovered_seconds_ + 1e-9 >= 0.20) {
      active_ = stopping_ = false;
      sag_seconds_ = slowdown_seconds_ = recovered_seconds_ = 0.0;
    }
  }

  std::optional<double> stance_height_m_;
  double sag_seconds_ = 0.0;
  double slowdown_seconds_ = 0.0;
  double recovered_seconds_ = 0.0;
  bool turn_limited_ = false;
  double turn_dwell_s_ = 0., turn_cap_ = 0.;
  bool active_ = false;
  bool stopping_ = false;
};

}  // namespace custom_dog_control
