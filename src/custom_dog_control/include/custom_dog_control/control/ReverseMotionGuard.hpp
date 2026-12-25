#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

// Braking completes at a confirmed stop. A reverse-only interlock remains
// until the body and rear torque requests have recovered.
class ReverseMotionGuard {
 public:
  void ObserveStance(double height_m, double rear_calf_torque_ratio, bool quiet, double dt,
                     double nominal_height_m = kDefaultNominalHeightM, bool supported = true) {
    if (!quiet || !std::isfinite(height_m) || !std::isfinite(dt) || dt <= 0.0) {
      quiet_seconds_ = recovered_s_ = partial_s_ = 0.0;
      return;
    }
    quiet_seconds_ = std::min(0.08, quiet_seconds_ + std::min(dt, 0.004));
    if (braking_) return;
    if (reverse_inhibited_ || restricted_) {
      // Keep the captured height frozen. A single high bounce is not a recovery.
      recovered_s_ = supported && ReadyToResume(height_m) && rear_calf_torque_ratio < .90
          ? std::min(.080, recovered_s_ + std::min(dt, .004)) : 0.;
      // A level, loaded stance just below the full rearm target can
      // resume at creep speed. Do not ratchet the old height down.
      const bool partial = armed_ && supported && stance_height_m_ && height_m >= *stance_height_m_ - .009 &&
          height_m >= nominal_height_m - .015 && rear_calf_torque_ratio < .75;
      partial_s_ = partial ? std::min(.240, partial_s_ + std::min(dt, .004)) : 0.;
      if (recovered_s_ < .080) {
        if (partial_s_ >= .240) {
          reverse_inhibited_ = false;
          restricted_ = true;
        } else if (restricted_ && !partial && recovered_s_ == 0.) {
          reverse_inhibited_ = true;
          restricted_ = false;
        }
        return;
      }
      reverse_inhibited_ = restricted_ = false;
      partial_s_ = 0.;
    }
    constexpr double kHeightFilterTimeSeconds = 0.20;
    // A high stance after assisted recovery must not set a rearm
    // threshold above the height the parked WBC is asked to reach.
    height_m = std::min(height_m, nominal_height_m);
    const double previous = stance_height_m_.value_or(height_m);
    const double alpha = -std::expm1(-dt / kHeightFilterTimeSeconds);
    stance_height_m_ = previous + alpha * (height_m - previous);
  }

  bool Update(double height_m, bool walking, double requested_vx, double submitted_vx,
              double rear_calf_torque_ratio, double dt) {
    if (braking_) return true;
    const double threshold = reverse_intent_seconds_ >= 0.064 ? -0.01 : -0.02;
    if (!walking || reverse_inhibited_ || !(requested_vx <= threshold && submitted_vx <= threshold) ||
        !std::isfinite(dt) || dt <= 0.0) {
      reverse_intent_seconds_ = 0.0;
      torque_time_s_ = 0.0;
      return false;
    }
    const double tick = std::min(dt, 0.004);
    reverse_intent_seconds_ = std::min(0.064, reverse_intent_seconds_ + tick);
    if (reverse_intent_seconds_ < 0.064) return false;

    constexpr double kMaxSagM = 0.01;
    constexpr double kHighTorqueRatio = 0.90;
    constexpr double kHighTorqueDwellSeconds = 0.04;
    if (std::isfinite(rear_calf_torque_ratio) && rear_calf_torque_ratio >= kHighTorqueRatio) {
      torque_time_s_ += tick;
    } else {
      torque_time_s_ = 0.0;
    }
    const bool sagged = stance_height_m_ && std::isfinite(height_m) &&
        height_m <= *stance_height_m_ - kMaxSagM;
    braking_ = sagged || torque_time_s_ + 1e-9 >= kHighTorqueDwellSeconds;
    reverse_inhibited_ = braking_;
    if (braking_) restricted_ = false;
    return braking_;
  }

  std::optional<double> recoveryThreshold() const {
    if (!stance_height_m_) return std::nullopt;
    return *stance_height_m_ - 0.005;
  }
  // A held or stale message cannot count as a sequence of neutral inputs.
  void RequireNeutral() { armed_ = false; neutral_start_ = last_input_ = -1.; }
  bool waitingNeutral() const { return !armed_ && !reverse_inhibited_; }
  bool ObserveNeutral(double stamp, bool fresh, double vx) {
    if (!waitingNeutral()) return false;
    if (!fresh || !std::isfinite(stamp) || vx != 0.) {
      neutral_start_ = -1.;
      return false;
    }
    if (stamp == last_input_) return false;
    if (neutral_start_ < 0. || stamp < last_input_ || stamp-last_input_ > 0.050) neutral_start_ = stamp;
    last_input_ = stamp;
    armed_ = stamp-neutral_start_ >= 0.100-1e-9;
    return armed_;
  }
  bool reverseBlocked() const { return reverse_inhibited_ || !armed_; }

  bool restricted() const { return restricted_; }
  double LimitRequest(double vx) const {
    if (reverseBlocked()) return std::max(0., vx);
    return restricted_ ? std::max(-.20, vx) : vx;
  }
  bool braking() const { return braking_; }
  bool reverseInhibited() const { return reverse_inhibited_; }
  bool AllowsOtherMotion() const { return !reverse_inhibited_ || quiet_seconds_ >= 0.08; }

  void FinishStop() {
    if (!braking_) return;
    braking_ = false;
    partial_s_ = 0.;
    reverse_intent_seconds_ = torque_time_s_ = quiet_seconds_ = recovered_s_ = 0.0;
  }

  void Reset() { *this = {}; }

 private:
  bool ReadyToResume(double measured_height_m) const {
    constexpr double kMaxRecoveredSagM = 0.005;
    return std::isfinite(measured_height_m) &&
        (!stance_height_m_ || measured_height_m >= *stance_height_m_ - kMaxRecoveredSagM);
  }

  std::optional<double> stance_height_m_;
  double reverse_intent_seconds_ = 0.0;
  double torque_time_s_ = 0.0;
  double quiet_seconds_ = 0.0, recovered_s_ = 0.;
  bool restricted_ = false;
  double partial_s_ = 0.;
  bool armed_ = true;
  double neutral_start_ = -1., last_input_ = -1.;
  bool braking_ = false;
  bool reverse_inhibited_ = false;
};

}  // namespace custom_dog_control
