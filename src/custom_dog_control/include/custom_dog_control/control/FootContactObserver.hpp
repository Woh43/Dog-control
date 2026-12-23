#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

// Evidence against the no-slip/flat-floor observation, not a force sensor.
// Never promotes a swing leg to support or changes the WBC contact set.
class FootContactObserver {
 public:
  enum State { Unknown, Swing, EarlyCandidate, Consistent, MissingCandidate,
               SlipCandidate, WeakSupportCandidate, LandingPending };
  using Values = std::array<double, kLegCount>;
  struct Sample {
    double gap_m;       // predicted sole height above the estimator's local z=0
    double vz_mps;      // innovation before the current kinematic correction
    double xy_mps;      // tangential innovation norm, after rolling compensation
    double calf_residual_nm;  // uncalibrated witness, never a measured ground force
  };
  struct Report {
    bool valid = false;
    std::array<int, kLegCount> state{};
    Values gap_m{}, vz_mps{}, xy_mps{}, calf_residual_nm{};
    Values velocity_noise_scale{1., 1., 1., 1.};
    // Preserve short events between 10 Hz diagnostic messages.
    std::array<std::uint64_t, kLegCount> early{}, missing{}, slip{}, weak{};
  };

  const Report& report() const { return report_; }
  void Reset() { *this = {}; }
  void Invalidate() {
    history_ = {};
    report_.valid = false;
    report_.state.fill(Unknown);
    report_.velocity_noise_scale.fill(1.);
  }

  void Update(const std::array<Sample, kLegCount>& feet,
              const std::array<bool, kLegCount>& planned, const Values& trust,
              double dt, bool apply, bool stop_transfer = false) {
    // A scheduling gap cannot stand in for consecutive independent samples.
    if (!std::isfinite(dt) || dt <= 0. || dt > .012) {
      Invalidate();
      return;
    }
    report_.valid = true;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      const auto& f = feet[i];
      auto& h = history_[i];
      report_.gap_m[i] = f.gap_m;
      report_.vz_mps[i] = f.vz_mps;
      report_.xy_mps[i] = f.xy_mps;
      report_.calf_residual_nm[i] = f.calf_residual_nm;
      if (!valid(f)) {
        report_.valid = false;
        h = {};
        report_.state[i] = Unknown;
        report_.velocity_noise_scale[i] = 1.;
        continue;
      }
      // The stop transfer mask denotes admitted supports, not the gait
      // schedule. All four feet are expected down, even during probing.
      const bool expected = stop_transfer || planned[i];
      const bool pending = stop_transfer && (!planned[i] || trust[i] < 1.);
      if (expected != h.planned) {
        h = {};
        h.planned = expected;
      }
      bool steady_peer = false;
      int loaded_peers = 0;
      double peer_z_sum = 0.;
      for (std::size_t j = 0; j < kLegCount; ++j) {
        const auto& p = feet[j];
        if (j == i || !planned[j] || !(trust[j] >= .95) || !valid(p) ||
            std::abs(p.vz_mps) > .16 || p.xy_mps > .28 || std::abs(p.gap_m) > .025) continue;
        steady_peer = true;
        if (quiet(p) && std::isfinite(p.calf_residual_nm) && std::abs(p.calf_residual_nm) > 3.) {
          ++loaded_peers;
          peer_z_sum += p.gap_m;
        }
      }

      State candidate = pending ? LandingPending : expected ? Consistent : Swing;
      double dwell = 0.;
      if (!expected) {
        // Require an actual lift and descent. A motionless foot at lift-off
        // or at the apex is not evidence of premature touchdown.
        h.lifted |= f.gap_m > .035;
        h.descended |= h.lifted && f.vz_mps < -.25;
        if (h.descended && steady_peer && std::abs(f.gap_m) < .020 &&
            std::abs(f.vz_mps) < .12 && f.xy_mps < .30) {
          candidate = EarlyCandidate;
          dwell = .012;
        }
      } else if (steady_peer) {
        if (f.gap_m > .035 || std::abs(f.vz_mps) > .40) {
          candidate = MissingCandidate;
          dwell = .012;
        } else if (std::abs(f.gap_m) <= .025 && std::abs(f.vz_mps) < .18 && f.xy_mps > .60) {
          candidate = SlipCandidate;
          dwell = .020;
        } else if (loaded_peers >= 2 && quiet(f) && std::isfinite(f.calf_residual_nm) &&
                   std::abs(f.calf_residual_nm) < 1.5 &&
                   f.gap_m - peer_z_sum / loaded_peers > .012) {
          candidate = WeakSupportCandidate;
          dwell = .060;
        }
      } else {
        candidate = pending ? LandingPending : Unknown;
      }

      // Limit credit for a late cycle. With a typical 4 ms period this
      // requires 4/6/16 consecutive samples for 12/20/60 ms respectively.
      const bool vertical_motion = candidate == MissingCandidate && std::abs(f.vz_mps) > .40;
      // A stationary foot above the assumed floor can be on a step. Do not
      // use time spent there to qualify a single subsequent velocity spike.
      h.age = h.pending == candidate && h.vertical_motion == vertical_motion
          ? std::min(.1, h.age + std::min(dt, .004)) : 0.;
      h.vertical_motion = vertical_motion;
      h.pending = candidate;
      const bool confirmed = h.age + 1e-9 >= dwell;
      if (confirmed && h.state != candidate) {
        h.state = candidate;
        if (candidate == EarlyCandidate) ++report_.early[i];
        if (candidate == MissingCandidate) ++report_.missing[i];
        if (candidate == SlipCandidate) ++report_.slip[i];
        if (candidate == WeakSupportCandidate) ++report_.weak[i];
      }
      report_.state[i] = h.state;
      // Only a sustained velocity contradiction with an independent peer
      // can affect the filter. Height alone can also mean a slope or step.
      const bool moving = vertical_motion || candidate == SlipCandidate;
      const bool reduce = apply && planned[i] && trust[i] > 0. && steady_peer &&
                          confirmed && moving;
      h.weight = planned[i] && steady_peer
          ? std::clamp(h.weight + (reduce ? dt / .012 : -dt / .032), 0., 1.) : 0.;
      report_.velocity_noise_scale[i] = apply ? 1. + 3. * h.weight : 1.;
    }
  }

 private:
  struct History {
    bool planned = false, lifted = false, descended = false, vertical_motion = false;
    State pending = Unknown, state = Unknown;
    double age = 0., weight = 0.;
  };
  static bool valid(const Sample& f) {
    return std::isfinite(f.gap_m) && std::isfinite(f.vz_mps) && std::isfinite(f.xy_mps);
  }
  static bool quiet(const Sample& f) {
    return std::abs(f.vz_mps) < .06 && f.xy_mps < .12;
  }
  std::array<History, kLegCount> history_{};
  Report report_{};
};

}  // namespace custom_dog_control
