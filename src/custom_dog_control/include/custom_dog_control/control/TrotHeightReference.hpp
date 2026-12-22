#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "custom_dog_control/control/StanceHeightRecovery.hpp"

namespace custom_dog_control {

// Preserve the height of the preceding quiet stance when the outgoing
// diagonal is about to unload. This reference acts only on WBC base z.
class TrotHeightReference {
 public:
  static constexpr double kMaxExtraAcceleration = 1.0;  // m/s²

  std::optional<StanceHeightReference> Update(
      std::optional<double> stance_height, double nominal_height,
      double z, double vz, std::optional<double> seconds_to_unload,
      bool walking, bool guard_active, double dt) {
    if (!stance_height || !std::isfinite(*stance_height) || !std::isfinite(nominal_height) ||
        !std::isfinite(z) || !std::isfinite(vz) || !std::isfinite(dt) || dt <= 0.0) {
      Reset();
      return std::nullopt;
    }
    const double target = std::min(*stance_height, nominal_height);
    const bool overlap = seconds_to_unload && std::isfinite(*seconds_to_unload) &&
                         *seconds_to_unload >= 0.0 && *seconds_to_unload <= 0.060;
    double demand = 0.0;
    if (guard_active && extra_acceleration_ > 0.0) {
      // Let an existing early reference continue into the normal recovery.
      // If the guard intervened first, its measured-state ramp owns the task.
      demand = kMaxExtraAcceleration;
    } else if (!guard_active && walking && (overlap || extra_acceleration_ > 0.0)) {
      const double preview = overlap ? *seconds_to_unload : 0.0;
      const double predicted_z = z + std::min(0.0, vz) * preview;
      // Ignore the first 4 mm and smoothly reach the moving recovery budget
      // over another 10 mm. After unloading, use current sag until recovery.
      demand = kMaxExtraAcceleration * std::clamp((target - predicted_z - 0.004) / 0.010, 0.0, 1.0);
    }
    const double step = kMaxExtraAcceleration * std::min(dt, 0.004) / 0.040;
    extra_acceleration_ += std::clamp(demand - extra_acceleration_, -step, step);
    if (extra_acceleration_ <= 0.0) return std::nullopt;
    return StanceHeightReference{target, 0.0, extra_acceleration_, false};
  }

  void Reset() { extra_acceleration_ = 0.0; }
  bool active() const { return extra_acceleration_ > 0.0; }

 private:
  double extra_acceleration_ = 0.0;
};

}  // namespace custom_dog_control
