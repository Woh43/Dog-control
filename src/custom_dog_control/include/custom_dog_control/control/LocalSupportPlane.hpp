#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include "custom_dog_control/control/FootContactObserver.hpp"
#include "custom_dog_control/control/StanceContactTransfer.hpp"

namespace custom_dog_control {

// Fit dz = sx*dx + sy*dy from simultaneous trusted foot pairs. A single
// diagonal cannot determine a plane. Pair differences cancel the unknown
// base translation (including KF height drift across successive diagonals).
// Never infer absolute terrain height or grant a contact from this fit.
class LocalSupportPlane {
 public:
  void Reset() { *this = {}; }

  static bool Loaded(const FootContactObserver::Report& evidence, std::size_t i,
                     double trust, double normal_n) {
    return evidence.valid && evidence.state[i] == FootContactObserver::Consistent &&
        trust >= .95 && std::isfinite(normal_n) && normal_n > 5. &&
        std::isfinite(evidence.calf_residual_nm[i]) && evidence.calf_residual_nm[i] > 1.5 &&
        std::abs(evidence.vz_mps[i]) <= .16 && evidence.xy_mps[i] <= .28;
  }

  void Observe(const FootVerticalKinematics& feet, const FootContactObserver::Report& evidence,
               const std::array<double, kLegCount>& trust,
               const std::array<double, kLegCount>& normal_n,
               double now, double x, double y, double dt) {
    gaps_.reset();
    if (!feet.valid || !feet.horizontal_valid || !evidence.valid ||
        !std::isfinite(now) || !std::isfinite(x) || !std::isfinite(y) ||
        !(dt > 0. && dt <= .012) || (last_time_ && (now <= *last_time_ || now - *last_time_ > .020))) {
      Reset();
      return;
    }
    last_time_ = now;
    const double step = std::min(dt, .004);
    std::array<bool, kLegCount> good{};
    for (std::size_t i = 0; i < kLegCount; ++i) {
      good[i] = Loaded(evidence, i, trust[i], normal_n[i]) &&
          std::isfinite(feet.horizontal_m[i][0]) && std::isfinite(feet.horizontal_m[i][1]) &&
          std::isfinite(feet.height_m[i]);
    }

    double xx = 0., xy = 0., yy = 0., xz = 0., yz = 0.;
    bool fresh = false;
    std::size_t k = 0;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      for (std::size_t j = i + 1; j < kLegCount; ++j) {
        auto& pair = pairs_[k++];
        if (!pair.local(now, x, y) || rejected(evidence.state[i]) || rejected(evidence.state[j])) {
          pair = {};
        }
        if (good[i] && good[j]) {
          const double dx = feet.horizontal_m[i][0] - feet.horizontal_m[j][0];
          const double dy = feet.horizontal_m[i][1] - feet.horizontal_m[j][1];
          const double dz = feet.height_m[i] - feet.height_m[j];
          if (std::hypot(dx, dy) < .10 || std::abs(dz) > .15 * std::hypot(dx, dy) + .006) {
            pair = {};
          } else {
            pair.dwell = std::min(.012, pair.dwell + step);
            if (pair.dwell >= .012) {
              const double a = pair.valid && now - pair.t <= .024 ? step / (.024 + step) : 1.;
              pair.dx += a * (dx - pair.dx);
              pair.dy += a * (dy - pair.dy);
              pair.dz += a * (dz - pair.dz);
              pair.x = x;
              pair.y = y;
              pair.t = now;
              pair.valid = fresh = true;
            }
          }
        } else {
          pair.dwell = 0.;
        }
        if (!pair.valid) continue;
        xx += pair.dx * pair.dx;
        xy += pair.dx * pair.dy;
        yy += pair.dy * pair.dy;
        xz += pair.dx * pair.dz;
        yz += pair.dy * pair.dz;
      }
    }
    const double det = xx * yy - xy * xy;
    if (!(det > .0004 && det > .025 * (xx + yy) * (xx + yy))) {
      ClearFit();
      return;
    }
    const GroundSlope sample{(yy * xz - xy * yz) / det, (xx * yz - xy * xz) / det};
    if (!(std::hypot(sample[0], sample[1]) <= .15)) {
      ClearFit();
      return;
    }
    for (const auto& pair : pairs_) {
      if (pair.valid && !(std::abs(pair.dx * sample[0] + pair.dy * sample[1] - pair.dz) <= .006)) {
        ClearFit();
        return;
      }
    }
    if (!fresh) return;
    if (!filtered_ || std::hypot((*filtered_)[0] - sample[0], (*filtered_)[1] - sample[1]) > .025) {
      ClearFit();
      filtered_ = sample;
    }
    for (int j = 0; j < 2; ++j)
      (*filtered_)[j] += step / (.04 + step) * (sample[j] - (*filtered_)[j]);
    stable_s_ = std::min(.040, stable_s_ + step);
    updated_ = now;
    if (stable_s_ < .040) return;

    // Only the gradient crosses steps. Reconstruct the local intercept from
    // currently loaded feet, in the current base-relative frame.
    std::array<double, kLegCount> gap{};
    double z = 0.;
    int count = 0;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      gap[i] = feet.height_m[i] - (*filtered_)[0] * feet.horizontal_m[i][0]
                                - (*filtered_)[1] * feet.horizontal_m[i][1];
      if (!std::isfinite(gap[i])) return;
      if (good[i]) { z += gap[i]; ++count; }
    }
    if (count < 2) return;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      gap[i] -= z / count;
      if (good[i] && std::abs(gap[i]) > .006) return;
    }
    gaps_ = gap;
  }

  const std::optional<std::array<double, kLegCount>>& gaps() const {
    return gaps_;
  }

  std::optional<GroundSlope> slope(double now, double x, double y) const {
    if (!filtered_ || stable_s_ < .040 || !(now >= updated_ && now - updated_ <= .20))
      return std::nullopt;
    for (const auto& pair : pairs_) {
      if (pair.valid && !pair.local(now, x, y)) return std::nullopt;
    }
    return filtered_;
  }

 private:
  struct Pair {
    bool valid = false;
    double dx = 0., dy = 0., dz = 0., x = 0., y = 0., t = 0., dwell = 0.;
    bool local(double now, double px, double py) const {
      return !valid || (now >= t && now - t <= .45 && std::hypot(px - x, py - y) <= .35);
    }
  };
  static bool rejected(int state) {
    return state == FootContactObserver::WeakSupportCandidate ||
           state == FootContactObserver::SlipCandidate ||
           state == FootContactObserver::MissingCandidate;
  }
  void ClearFit() { filtered_.reset(); stable_s_ = 0.; }
  std::array<Pair, kLegCount * (kLegCount - 1) / 2> pairs_{};
  std::optional<std::array<double, kLegCount>> gaps_;
  std::optional<double> last_time_;
  std::optional<GroundSlope> filtered_;
  double updated_ = 0., stable_s_ = 0.;
};

}  // namespace custom_dog_control
