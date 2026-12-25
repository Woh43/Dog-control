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
  bool parked_recovery_trial = false;
  bool weak_front_support = false;
  std::optional<std::size_t> weak_front_leg = std::nullopt;
  bool allow_tracking_replan = false;
  bool lateral_recenter = false;
  double lateral_shift_m = 0.;
};

class StanceHeightRecovery {
 public:
  void Reset() {
    reference_.reset();
    parked_on_confirmed_support_ = false;
    tilt_dwell_s_ = center_dwell_s_ = 0.;
    leveling_ = false;
    lateral_active_ = false;
    lateral_dwell_s_ = 0.;
    lateral_error_m_ = std::numeric_limits<double>::quiet_NaN();
    center_error_m_ = std::numeric_limits<double>::quiet_NaN();
    standing_up_ = false;
  }

  void AfterStandUp() {
    Reset();
    standing_up_ = true;
    ++episode_;
  }

  double lateralError() const { return lateral_error_m_; }
  double centerError() const { return center_error_m_; }

  // Initial standing has no parking transfer. Wait for PD handoff and
  // sustained quiet four-foot support before even creating a lift reference.
  void ObserveCenter(bool quiet, double error_m, double z, double vz, double dt,
                     double lateral_m = 0.) {
    center_error_m_ = error_m;
    lateral_error_m_ = lateral_m;
    const bool eligible = (standing_up_ || parked_on_confirmed_support_) && quiet &&
        std::isfinite(error_m) && std::isfinite(z) && std::isfinite(vz) &&
        std::isfinite(dt) && dt > 0. && dt <= .02;
    const double dwell = standing_up_ ? .20 : .15;
    const auto observe = [&](double& timer, bool condition) {
      timer = eligible && condition ? std::min(dwell, timer + std::min(dt, .004)) : 0.;
    };
    observe(center_dwell_s_, std::abs(error_m) >= .025);
    observe(lateral_dwell_s_, std::isfinite(lateral_m) && std::abs(lateral_m) >= .015);
    if (!eligible || !std::isfinite(lateral_m) || std::abs(lateral_m) <= .005) lateral_active_ = false;
    if (lateral_dwell_s_ >= dwell) lateral_active_ = true;
    if (center_dwell_s_ < dwell && !lateral_active_) return;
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
  bool parked() const { return parked_on_confirmed_support_; }
  void RequestParkedRecovery() {
    if (parked()) reference_->anchor_confirmed_support = true;
  }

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
    constexpr double degree = 0.017453292519943295;
    const bool eligible = leveling_ ? !off_center && std::abs(tilt_rad) <= .5 * degree
                                    : off_center || std::abs(tilt_rad) >= degree;
    if (!stable_stance || !std::isfinite(tilt_rad) || !eligible ||
        !std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 0.02) {
      tilt_dwell_s_ = 0.0;
      return;
    }
    tilt_dwell_s_ += std::min(dt_s, .004);
    const double dwell = leveling_ ? .40 : (off_center ? .15 : .30);
    if (tilt_dwell_s_ >= dwell) {
      leveling_ = !leveling_;
      tilt_dwell_s_ = 0.;
    }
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
    // Only release the tilt request. Height, load and COM recovery own
    // independent anchors and must survive an already level body.
    auto sample = *reference_;
    sample.anchor_confirmed_support |= leveling_;
    sample.lateral_recenter = lateral_active_;
    return sample;
  }

 private:
  std::optional<StanceHeightReference> reference_;
  bool parked_on_confirmed_support_ = false;
  double tilt_dwell_s_ = 0.0;
  double lateral_error_m_ = std::numeric_limits<double>::quiet_NaN();
  double lateral_dwell_s_ = 0.;
  bool lateral_active_ = false;
  double center_dwell_s_ = 0.;
  double center_error_m_ = std::numeric_limits<double>::quiet_NaN();
  bool leveling_ = false;
  bool standing_up_ = false;
  std::size_t episode_ = 0;
};

}  // namespace custom_dog_control
