#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <cstddef>
#include <limits>

namespace custom_dog_control {

struct StanceHeightReference {
  double position_m;
  double velocity_mps;
  // Positive only for moving recovery, where this is an additive task limit.
  double extra_acceleration_limit_mps2 = 0.0;
  bool anchor_confirmed_support = false;
  bool recenter = false;
  double forward_shift_m = 0.;
  std::size_t episode = 0;
  double nominal_support_offset_m = 0.;
  bool parked_four_support = false;
};

class StanceHeightRecovery {
 public:
  void Reset() {
    reference_.reset();
    parked_on_confirmed_support_ = false;
    tilt_dwell_s_ = center_dwell_s_ = 0.;
    center_error_m_ = std::numeric_limits<double>::quiet_NaN();
    standing_up_ = false;
  }

  void AfterStandUp() {
    Reset();
    standing_up_ = true;
    ++episode_;
  }

  double centerError() const { return center_error_m_; }

  // Initial standing has no parking transfer. Wait for PD handoff and
  // sustained quiet four-foot support before even creating a lift reference.
  void ObserveCenter(bool quiet, double error_m, double z, double vz, double dt) {
    center_error_m_ = error_m;
    if ((!standing_up_ && !parked_on_confirmed_support_) || !quiet ||
        !std::isfinite(error_m) || !std::isfinite(z) || !std::isfinite(vz) ||
        !std::isfinite(dt) || dt <= 0. || dt > .02 || std::abs(error_m) < .025) {
      center_dwell_s_ = 0.;
      return;
    }
    const double dwell = standing_up_ ? .20 : .15;
    center_dwell_s_ = std::min(dwell, center_dwell_s_ + std::min(dt, .004));
    if (center_dwell_s_ < dwell) return;
    if (!reference_) reference_ = StanceHeightReference{z, std::clamp(vz, -.08, .08)};
    reference_->anchor_confirmed_support = true;
    reference_->episode = episode_;
  }

  std::optional<StanceHeightReference> Start(double measured_z_m, double measured_vz_mps,
                                             bool anchor_confirmed_support = false) {
    Reset();
    if (!std::isfinite(measured_z_m) || !std::isfinite(measured_vz_mps)) {
      return std::nullopt;
    }
    reference_ = StanceHeightReference{measured_z_m, measured_vz_mps, 0.0, anchor_confirmed_support};
    return reference_;
  }

  bool active() const { return reference_.has_value(); }

  void StartAfterParking(double z_m, double vz_mps, bool support_confirmed, bool recover_height) {
    Start(z_m, vz_mps, support_confirmed && recover_height);
    parked_on_confirmed_support_ = support_confirmed && active();
    if (reference_) {
      reference_->episode = ++episode_;
      reference_->parked_four_support = parked_on_confirmed_support_;
    }
  }

  // A reverse-only recovery can become necessary *after* handoff. Re-use
  // the existing bounded trajectory and AdvanceLift's quiet re-acquisition.
  void ObserveReverseSag(bool stable, bool below_frozen_target) {
    if (stable && parked_on_confirmed_support_ && reference_ && below_frozen_target)
      reference_->anchor_confirmed_support = true;
  }

  // A near-nominal height at handoff can coexist with persistent pitch or roll.
  // Observe only post-transfer four-foot stance, including tilt appearing later.
  void ObserveParkedTilt(bool stable_stance, double tilt_rad, double dt_s,
                         bool off_center = false) {
    if (!parked_on_confirmed_support_ || reference_->anchor_confirmed_support) return;
    constexpr double trigger_rad = 0.05235987756;  // 3 degrees
    constexpr double dwell_s = 0.15;
    if (!stable_stance || !std::isfinite(tilt_rad) || (!off_center && tilt_rad < trigger_rad) ||
        !std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 0.02) {
      tilt_dwell_s_ = 0.0;
      return;
    }
    tilt_dwell_s_ += dt_s;
    if (tilt_dwell_s_ >= dwell_s) reference_->anchor_confirmed_support = true;
  }

  std::optional<StanceHeightReference> Advance(double dt_s, double target_height_m,
                                                double max_speed_mps, double max_acceleration_mps2) {
    if (!reference_ || !std::isfinite(dt_s) || dt_s <= 0.0 ||
        !std::isfinite(target_height_m) || !std::isfinite(max_speed_mps) ||
        max_speed_mps <= 0.0 || !std::isfinite(max_acceleration_mps2) ||
        max_acceleration_mps2 <= 0.0) {
      return std::nullopt;
    }
    const auto previous = *reference_;
    const double slowdown_time = max_speed_mps / max_acceleration_mps2;
    const double desired_velocity = std::clamp(
        (target_height_m - previous.position_m) / slowdown_time,
        -max_speed_mps, max_speed_mps);
    const double max_velocity_step = max_acceleration_mps2 * dt_s;
    // An inherited velocity may be above the speed limit. Brake toward the
    // limit on the same acceleration budget so the initial pair stays continuous.
    const double velocity = previous.velocity_mps + std::clamp(
        desired_velocity - previous.velocity_mps, -max_velocity_step, max_velocity_step);
    const double position = previous.position_m + 0.5 * (previous.velocity_mps + velocity) * dt_s;
    if (!std::isfinite(position) || !std::isfinite(velocity)) return std::nullopt;
    reference_->position_m = position;
    reference_->velocity_mps = velocity;
    return reference_;
  }

 private:
  std::optional<StanceHeightReference> reference_;
  bool parked_on_confirmed_support_ = false;
  double tilt_dwell_s_ = 0.0;
  double center_dwell_s_ = 0.;
  double center_error_m_ = std::numeric_limits<double>::quiet_NaN();
  bool standing_up_ = false;
  std::size_t episode_ = 0;
};

}  // namespace custom_dog_control
