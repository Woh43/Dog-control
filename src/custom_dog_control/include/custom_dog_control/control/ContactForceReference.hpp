#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

struct ContactForceReference {
  std::array<double, 3 * kLegCount> force{};
  double feedback_scale = 1.0;
};

// The four-foot policy supplies a signed net vertical force. During a stop
// some of its feet may still be unavailable. Redistribute that one budget on
// the currently feasible references before WBC forms its momentum-rate task.
inline std::optional<std::array<double, 3 * kLegCount>> DistributeStopContactLoad(
    std::array<double, 3 * kLegCount> feasible,
    const std::array<double, 3 * kLegCount>& full_policy,
    const std::array<double, kLegCount>& load_fraction,
    const std::array<double, kLegCount>& max_normal,
    double weight_n, double max_vertical_correction_n) noexcept {
  double policy_total = 0.0, feasible_total = 0.0;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    policy_total += full_policy[3 * leg + 2];
    feasible_total += feasible[3 * leg + 2];
  }
  if (!std::isfinite(policy_total) || !std::isfinite(feasible_total) ||
      !std::isfinite(weight_n) || weight_n <= 0.0 ||
      std::isnan(max_vertical_correction_n) || max_vertical_correction_n < 0.0) {
    return std::nullopt;
  }
  const double target = std::clamp(policy_total, std::max(0.0, weight_n - max_vertical_correction_n),
                                   weight_n + max_vertical_correction_n);
  if (feasible_total > target) {
    // Shrinking whole vectors keeps friction, normal caps and load shares.
    const double ratio = target / feasible_total;
    for (auto& force : feasible) force *= ratio;
  } else {
    // Lost policy load goes to the fully qualified feet. An incoming foot can
    // keep its own capped reference or probe, but gets no share of a deficit.
    double deficit = target - feasible_total;
    for (std::size_t pass = 0; pass < kLegCount && deficit > 1e-9; ++pass) {
      std::size_t available = 0;
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        if (load_fraction[leg] == 1.0 && max_normal[leg] > feasible[3 * leg + 2]) ++available;
      }
      if (!available) break;
      const double share = deficit / static_cast<double>(available);
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        if (load_fraction[leg] != 1.0) continue;
        auto& normal = feasible[3 * leg + 2];
        const double increment = std::min(share, std::max(0.0, max_normal[leg] - normal));
        normal += increment;
        deficit -= increment;
      }
    }
  }
  return feasible;
}

// Take the largest feasible fraction of the feedback increment from a
// feasible nominal reference. Using one fraction for all feet scales their
// resultant force and moment correction together, at a fixed configuration.
// Each component uses the same friction pyramid as the WBC hard constraints.
// The optional vertical bound limits the net correction to feasible nominal
// forces, in newtons. It does not impose a minimum load on any foot.
inline std::optional<ContactForceReference> LimitContactForceReference(
    const std::array<double, 3 * kLegCount>& feedback,
    const std::array<double, 3 * kLegCount>& nominal,
    const std::array<bool, kLegCount>& support,
    const std::array<double, kLegCount>& max_normal,
    double friction,
    double max_total_vertical_feedback_n = std::numeric_limits<double>::infinity()) noexcept {
  if (!std::isfinite(friction) || friction < 0.0 ||
      std::isnan(max_total_vertical_feedback_n) || max_total_vertical_feedback_n < 0.0) {
    return std::nullopt;
  }
  ContactForceReference result;
  std::array<double, 3 * kLegCount> delta{};
  double total_vertical_delta = 0.0;
  const auto restrict = [&result](double slack, double increment) {
    if (increment > 0.0) {
      result.feedback_scale = std::min(result.feedback_scale, slack / increment);
    }
  };
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (!support[leg]) continue;
    const auto i = 3 * leg;
    const double max_z = max_normal[leg];
    if (std::isnan(max_z) || max_z < 0.0) return std::nullopt;
    for (std::size_t j = i; j < i + 3; ++j) {
      if (!std::isfinite(feedback[j]) || !std::isfinite(nominal[j])) return std::nullopt;
    }
    const double z = std::clamp(nominal[i + 2], 0.0, max_z);
    if (!std::isfinite(friction * z)) return std::nullopt;
    result.force[i + 2] = z;
    result.force[i] = std::clamp(nominal[i], -friction * z, friction * z);
    result.force[i + 1] = std::clamp(nominal[i + 1], -friction * z, friction * z);
    for (std::size_t j = i; j < i + 3; ++j) {
      delta[j] = feedback[j] - result.force[j];
      if (!std::isfinite(delta[j])) return std::nullopt;
    }
    const double dz = delta[i + 2];
    total_vertical_delta += dz;
    restrict(z, -dz);
    if (std::isfinite(max_z)) restrict(max_z - z, dz);
    for (std::size_t j = i; j < i + 2; ++j) {
      restrict(friction * z - result.force[j], delta[j] - friction * dz);
      restrict(friction * z + result.force[j], -delta[j] - friction * dz);
    }
  }
  if (std::isfinite(max_total_vertical_feedback_n)) {
    if (!std::isfinite(total_vertical_delta)) return std::nullopt;
    restrict(max_total_vertical_feedback_n, std::abs(total_vertical_delta));
  }
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (!support[leg]) continue;
    const auto i = 3 * leg;
    auto& z = result.force[i + 2];
    z = std::clamp(z + result.feedback_scale * delta[i + 2], 0.0, max_normal[leg]);
    for (std::size_t j = i; j < i + 2; ++j) {
      result.force[j] = std::clamp(result.force[j] + result.feedback_scale * delta[j],
                                   -friction * z, friction * z);
    }
  }
  return result;
}

}  // namespace custom_dog_control
