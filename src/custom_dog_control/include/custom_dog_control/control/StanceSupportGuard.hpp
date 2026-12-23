#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "custom_dog_control/control/FootContactObserver.hpp"

namespace custom_dog_control {

// Only qualify starts from stationary four-contact WBC samples. QP normal
// loads are a model estimate, never proof of physical foot contact.
class StanceSupportGuard {
 public:
  void Reset() { *this = {}; }

  static bool GeometrySafe(double pitch, double rear_knee) {
    return std::abs(pitch) <= kMaxPitch && std::isfinite(rear_knee) && rear_knee >= .080;
  }

  void Observe(bool valid, double pitch, double rear_knee, double front_ratio,
               double center_error, double dt,
               std::optional<std::size_t> unloaded = std::nullopt) {
    if (!valid || !(dt > 0. && dt <= .020) || !std::isfinite(pitch) ||
        !std::isfinite(rear_knee) || !std::isfinite(front_ratio) || !std::isfinite(center_error)) {
      Reset();
      return;
    }
    front_ratio_ = front_ratio;
    const double step = std::min(dt, .004);
    // The observer already requires a persistent quiet residual. Allow
    // this corroborated condition to intervene earlier than geometry alone.
    const bool corroborated = unloaded && *unloaded < 2 && center_error > .060 && front_ratio < .25;
    const bool weak = (center_error > .075 && front_ratio < .25) || corroborated;
    weak_leg_ = corroborated ? unloaded : std::nullopt;
    weak_s_ = weak ? std::min(.060, weak_s_ + step) : 0.;
    if (weak_s_ >= .060) recovering_ = true;
    const bool safe = GeometrySafe(pitch, rear_knee) && front_ratio >= .20;
    ready_s_ = safe && !(recovering_ && weak) ? std::min(.100, ready_s_ + step) : 0.;
    if (ready_s_ >= .100) recovering_ = false;
    reason_ = std::abs(pitch) > kMaxPitch ? "pitch" :
        rear_knee < .080 ? "rear_knee" : front_ratio < .20 ? "front_load" :
        recovering_ ? "recovering" : ready() ? "ready" : "settling";
  }

  // Apply only to a confirmed parked stance. The effort cue must agree
  // with the solved forces, an overloaded rear and an independently
  // supported opposite front foot. Never add a contact on this evidence.
  static std::optional<std::size_t> UnloadedFront(
      const FootContactObserver::Report& evidence,
      const std::array<double, kLegCount>& fz, double weight) {
    if (!evidence.valid || !std::isfinite(weight) || weight <= 0. ||
        !std::all_of(fz.begin(), fz.end(), [](double n) { return std::isfinite(n); }) ||
        fz[2] + fz[3] < .65 * weight || fz[0] + fz[1] < .05 * weight) return std::nullopt;
    for (std::size_t i = 0; i < 2; ++i) {
      if (evidence.state[i] != FootContactObserver::WeakSupportCandidate ||
          fz[i] >= .05 * weight) continue;
      bool peers = true;
      for (std::size_t j = 0; j < kLegCount; ++j) {
        if (j != i) peers &= evidence.state[j] == FootContactObserver::Consistent &&
                             fz[j] > .02 * weight;
      }
      if (peers) return i;
    }
    return std::nullopt;
  }
  std::optional<std::size_t> weakFrontLeg() const {
    return recovering_ ? weak_leg_ : std::nullopt;
  }
  bool ready() const { return ready_s_ >= .100 && !recovering_; }
  bool recovering() const { return recovering_; }
  double frontRatio() const { return front_ratio_; }
  const char* reason() const { return reason_; }

 private:
  static constexpr double kMaxPitch = 0.13962634015954636;  // 8 degrees
  std::optional<std::size_t> weak_leg_;
  double ready_s_ = 0., weak_s_ = 0.;
  double front_ratio_ = std::numeric_limits<double>::quiet_NaN();
  bool recovering_ = false;
  const char* reason_ = "no_sample";
};

}  // namespace custom_dog_control
