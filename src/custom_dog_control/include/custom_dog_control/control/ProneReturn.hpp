#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include "custom_dog_control/control/JointCommandUtils.hpp"
#include "custom_dog_control/safety/SafetyMonitor.hpp"

namespace custom_dog_control {

// One explicit return based on the first calibrated sample of this START epoch.
// No motor permission is implied by a stored target or by a pending request.
class ProneReturn {
 public:
  enum class Result { Moving, Complete, Blocked };
  using Positions = std::array<double, kJointCount>;

  void Reset() { *this = {}; }
  void Capture(const JointSample& sample, const SafetyLimits& limits) {
    if (target_) return;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (!(sample.valid[i] >= .5) || !std::isfinite(sample.position[i]) ||
          sample.position[i] < limits.lower_position[i] ||
          sample.position[i] > limits.upper_position[i]) return;
    }
    // Keep the original START sample for the out-of-range restart check.
    // Only the commanded endpoint reserves room above the lower stop.
    target_ = sample.position;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const double reserve = i % kJointsPerLeg == 2 ? kCalfLowerReserveRad : kLowerReserveRad;
      endpoint_[i] = std::clamp(limits.lower_position[i] + reserve,
                                sample.position[i], limits.upper_position[i]);
    }
  }
  bool hasTarget() const { return target_.has_value(); }
  bool NearTarget(const JointSample& sample) const {
    if (!target_) return false;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (!(std::abs(sample.position[i] - (*target_)[i]) <= .05) ||
          !(std::abs(sample.velocity[i]) <= .5)) return false;
    }
    return true;
  }
  bool pending() const { return requested_at_.has_value(); }
  void Request(double now) {
    if (target_ && !pending()) requested_at_ = now;
  }
  void Cancel() {
    requested_at_.reset();
    quiet_s_ = 0.;
  }
  bool Expired(double now) const {
    return pending() && (now < *requested_at_ || now - *requested_at_ > 4.);
  }
  // A consistency check on the QP solution, not a foot force measurement.
  static bool Supporting(const std::array<double, kLegCount>& normal, double weight) {
    double sum = 0.;
    for (double force : normal) {
      if (!std::isfinite(force) || force <= 5.) return false;
      sum += force;
    }
    return weight > 0. && sum >= .85 * weight;
  }
  bool Ready(bool quiet, double dt) {
    quiet_s_ = pending() && quiet ? quiet_s_ + std::clamp(dt, 0., .004) : 0.;
    return quiet_s_ >= .12;
  }
  void Begin(const JointSample& measured, const HybridJointCommand& previous) {
    Cancel();
    start_ = measured.position;
    previous_ = previous;
    elapsed_s_ = settled_s_ = blocked_s_ = release_s_ = 0.;
  }

  Result Advance(const JointSample& measured, double dt, double duration,
                 double kp, double kd, HybridJointCommand& command) {
    if (!target_ || !std::isfinite(dt) || dt <= 0.) return Result::Blocked;
    // Never skip ahead after a scheduling stall. Ease in and out with zero
    // endpoint velocity and acceleration. The final calf target is close to
    // the mechanical limit, so never add a velocity or integral push.
    const double step = std::min(dt, .008);
    elapsed_s_ += step;
    constexpr double handoff_s = .25;
    const double phase = Smooth((elapsed_s_ - handoff_s) / duration);
    Positions reference;
    bool settled = true, blocked = false;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (!(measured.valid[i] >= .5) || !std::isfinite(measured.position[i]) ||
          !std::isfinite(measured.velocity[i])) return Result::Blocked;
      reference[i] = start_[i] + phase * (endpoint_[i] - start_[i]);
      blocked |= std::abs(reference[i] - measured.position[i]) > .25;
      // A loaded calf can settle slightly farther from its reserved endpoint.
      // This tolerance applies only to the dwell before unloading.
      const double tolerance = i % kJointsPerLeg == 2 ? .09 : .075;
      settled &= std::abs(endpoint_[i] - measured.position[i]) <= tolerance &&
                 std::abs(measured.velocity[i]) <= .35;
    }
    blocked_s_ = blocked ? blocked_s_ + step : 0.;
    if (blocked_s_ >= .25) return Result::Blocked;
    if (elapsed_s_ >= handoff_s + duration && release_s_ == 0.) {
      settled_s_ = settled ? settled_s_ + step : 0.;
      if (settled_s_ >= .12) release_s_ = step;
      else if (elapsed_s_ >= handoff_s + duration + 1.) return Result::Blocked;
    } else if (release_s_ > 0.) {
      release_s_ += step;
    }
    const double scale = 1. - Smooth(release_s_ / .25);
    if (scale <= 0.) return Result::Complete;
    auto pd = PositionPdCommand(reference, {kp * scale, kp * scale, kp * scale}, kd * scale);
    command = elapsed_s_ < handoff_s
        ? BlendHybridCommands(previous_, pd, measured, Smooth(elapsed_s_ / handoff_s)) : pd;
    return Result::Moving;
  }

 private:
  static double Smooth(double x) {
    x = std::clamp(x, 0., 1.);
    return x * x * x * (10. + x * (-15. + 6. * x));
  }

  static constexpr double kLowerReserveRad = .12;
  static constexpr double kCalfLowerReserveRad = .15;
  std::optional<Positions> target_;
  std::optional<double> requested_at_;
  Positions start_{}, endpoint_{};
  HybridJointCommand previous_{};
  double quiet_s_ = 0., elapsed_s_ = 0., settled_s_ = 0., blocked_s_ = 0., release_s_ = 0.;
};

}  // namespace custom_dog_control
