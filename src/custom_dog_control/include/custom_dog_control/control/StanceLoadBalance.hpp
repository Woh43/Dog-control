#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

using ContactForces = std::array<double, 3 * kLegCount>;
using StanceFeet = std::array<std::array<double, 3>, kLegCount>;

// Static vertical equilibrium in the gravity frame, using measured feet
// relative to the model COM. With four contacts there is one free load.
// Solve on the largest triangle and intersect that line with all force
// bounds before selecting the minimum-norm distribution.
inline std::optional<ContactForces> BalanceParkedStance(
    const StanceFeet& feet, const std::array<double, kLegCount>& caps, double weight_n,
    std::optional<std::size_t> weak_front_leg = std::nullopt) noexcept {
  if (!(weight_n > 0.) || !std::isfinite(weight_n)) return std::nullopt;
  for (const auto& foot : feet) {
    for (const double v : foot) if (!std::isfinite(v)) return std::nullopt;
  }
  const auto area = [&](int a, int b, int c) {
    return (feet[b][0] - feet[a][0]) * (feet[c][1] - feet[a][1]) -
           (feet[b][1] - feet[a][1]) * (feet[c][0] - feet[a][0]);
  };
  // Signed minors of [1, x, y] span its null space.
  std::array<double, 4> direction{area(1,2,3), -area(0,2,3), area(0,1,3), -area(0,1,2)};
  int free = 0;
  for (int i = 1; i < 4; ++i) {
    if (std::abs(direction[i]) > std::abs(direction[free])) free = i;
  }
  const double scale = direction[free];
  if (!(std::abs(scale) > .001)) return std::nullopt;
  const int a = (free + 1) % 4, b = (free + 2) % 4, c = (free + 3) % 4;
  const auto cross = [&](int i, int j) {
    return feet[i][0] * feet[j][1] - feet[i][1] * feet[j][0];
  };
  std::array<double, 4> base{};
  const double factor = weight_n / area(a, b, c);
  base[a] = factor * cross(b, c);
  base[b] = factor * cross(c, a);
  base[c] = factor * cross(a, b);
  const double floor = .02 * weight_n;
  double low = floor, high = weight_n, dot = 0., norm2 = 0.;
  for (int i = 0; i < 4; ++i) {
    if (!(caps[i] >= floor)) return std::nullopt;
    const double d = direction[i] /= scale;
    if (std::abs(d) < 1e-12) {
      if (!(base[i] >= floor && base[i] <= caps[i])) return std::nullopt;
    } else {
      const double u = (floor - base[i]) / d, v = (caps[i] - base[i]) / d;
      low = std::max(low, std::min(u, v));
      high = std::min(high, std::max(u, v));
    }
    dot += base[i] * d;
    norm2 += d * d;
  }
  if (low > high) return std::nullopt;
  double optimum = std::clamp(-dot / norm2, low, high);
  // Only use the remaining equilibrium degree of freedom. Request up
  // to 5% body weight on a corroborated weak foot, subject to the same
  // four force caps, support floors and exact pitch/roll balance.
  if (weak_front_leg && *weak_front_leg < 2) {
    const auto i = *weak_front_leg;
    const double deficit = .05 * weight_n - (base[i] + optimum * direction[i]);
    if (deficit > 0. && std::abs(direction[i]) > 1e-8) {
      optimum = std::clamp(optimum + deficit / direction[i], low, high);
    }
  }
  ContactForces result{};
  for (int i = 0; i < 4; ++i) {
    const double load = base[i] + optimum * direction[i];
    if (!(load >= floor - 1e-8 && load <= caps[i] + 1e-8)) return std::nullopt;
    result[3*i + 2] = std::clamp(load, floor, caps[i]);
  }
  return result;
}

// Quasi-static vertical forces about the URDF COM. The tripod is selected by
// the existing contact qualification, which is based on estimated kinematics.
// The fourth foot can receive only the caller's bounded soft probe.
inline std::optional<ContactForces> BalanceStanceTripod(
    const StanceFeet& xyz,
    const std::array<bool, kLegCount>& trusted,
    const std::array<double, kLegCount>& normal_caps,
    const std::array<double, 2>& com_xy,
    double weight_n, double probe_force_n) noexcept {
  if (std::count(trusted.begin(), trusted.end(), true) != 3 ||
      !std::isfinite(weight_n) || !std::isfinite(probe_force_n) ||
      probe_force_n < 0.0 || weight_n <= probe_force_n) {
    return std::nullopt;
  }

  std::array<std::size_t, 3> tripod{};
  std::size_t count = 0;
  std::size_t incoming = 0;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (trusted[leg]) tripod[count++] = leg;
    else incoming = leg;
  }
  const auto& a = xyz[tripod[0]];
  const auto& b = xyz[tripod[1]];
  const auto& c = xyz[tripod[2]];
  const std::array<double, 3> ab{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
  const std::array<double, 3> ac{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
  const double area_twice = ab[0] * ac[1] - ab[1] * ac[0];
  const double nx = ab[1] * ac[2] - ab[2] * ac[1];
  const double ny = ab[2] * ac[0] - ab[0] * ac[2];
  constexpr double min_area_twice_m2 = 0.015;
  constexpr double max_slope = 0.176327;  // 10 degrees
  if (!(std::abs(area_twice) >= min_area_twice_m2) ||
      !(std::hypot(nx, ny) <= max_slope * std::abs(area_twice)) ||
      !(probe_force_n <= normal_caps[incoming])) {
    return std::nullopt;
  }

  const auto& p = xyz[incoming];
  const double tripod_force = weight_n - probe_force_n;
  const double x = (weight_n * (com_xy[0] - a[0]) - probe_force_n * (p[0] - a[0])) / tripod_force;
  const double y = (weight_n * (com_xy[1] - a[1]) - probe_force_n * (p[1] - a[1])) / tripod_force;
  const double wb = (x * ac[1] - y * ac[0]) / area_twice;
  const double wc = (ab[0] * y - ab[1] * x) / area_twice;
  const std::array<double, 3> weights{1.0 - wb - wc, wb, wc};
  const std::array<double, 3> opposite_edge_length{
      std::hypot(c[0] - b[0], c[1] - b[1]), std::hypot(ac[0], ac[1]), std::hypot(ab[0], ab[1])};

  constexpr double min_edge_margin_m = 0.015;
  ContactForces result{};
  for (std::size_t i = 0; i < tripod.size(); ++i) {
    const double distance_to_edge = weights[i] * std::abs(area_twice) / opposite_edge_length[i];
    const double force = weights[i] * tripod_force;
    if (!(distance_to_edge >= min_edge_margin_m) ||
        !(force <= normal_caps[tripod[i]])) {
      return std::nullopt;
    }
    result[3 * tripod[i] + 2] = force;
  }
  result[3 * incoming + 2] = probe_force_n;
  return result;
}

// Restore the missing vertical load without granting a new contact. Keep
// probes and partly loaded feet at their current bounded references. When
// the COM lies outside a triangle (or there is only a diagonal), vertical
// equilibrium may be impossible. Minimize the residual roll/pitch moment
// on the available feet, retaining a small load on each qualified foot.
inline std::optional<ContactForces> BalanceStopSupport(
    const StanceFeet& arms, const ContactForces& target,
    const std::array<double, kLegCount>& fraction,
    const std::array<double, kLegCount>& caps, double weight_n) noexcept {
  if (!(weight_n > 0.) || !std::isfinite(weight_n)) return std::nullopt;
  std::array<double, kLegCount> load{}, floor{};
  double total = 0.;
  std::size_t count = 0;
  for (std::size_t i = 0; i < kLegCount; ++i) {
    load[i] = target[3 * i + 2];
    if (!std::isfinite(arms[i][0]) || !std::isfinite(arms[i][1]) ||
        !std::isfinite(load[i]) || !(load[i] >= 0. && load[i] <= caps[i])) return std::nullopt;
    total += load[i];
    if (fraction[i] == 1.) {
      floor[i] = std::min(.05 * weight_n, caps[i]);
      ++count;
    }
  }
  if (count < 2) return std::nullopt;
  const double goal = std::max(weight_n, total);
  if (count == 4) {
    if (auto balanced = BalanceParkedStance(arms, caps, goal)) return balanced;
  }
  // Add vertical deficit only. Then shift load between pairs at constant
  // total. Four passes suffice to exhaust all available headroom.
  for (std::size_t pass = 0; pass < kLegCount && total < goal - 1e-8; ++pass) {
    std::size_t free = 0;
    for (std::size_t i = 0; i < kLegCount; ++i)
      if (fraction[i] == 1. && load[i] < caps[i]) ++free;
    if (!free) break;
    const double step = (goal - total) / free;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      if (fraction[i] != 1.) continue;
      const double add = std::min(step, caps[i] - load[i]);
      load[i] += add;
      total += add;
    }
  }
  double mx = 0., my = 0.;
  for (std::size_t i = 0; i < kLegCount; ++i) {
    mx += arms[i][0] * load[i];
    my += arms[i][1] * load[i];
  }
  // Bounded pairwise coordinate descent, with a small penalty on
  // concentrating the load. No iterative QP or allocation on the RT path.
  constexpr double regularization_m2 = .0025;
  for (int pass = 0; pass < 6; ++pass) {
    for (std::size_t i = 0; i < kLegCount; ++i) {
      if (fraction[i] != 1.) continue;
      for (std::size_t j = i + 1; j < kLegCount; ++j) {
        if (fraction[j] != 1.) continue;
        const double dx = arms[i][0] - arms[j][0], dy = arms[i][1] - arms[j][1];
        const double lo = std::max(floor[i] - load[i], load[j] - caps[j]);
        const double hi = std::min(caps[i] - load[i], load[j] - floor[j]);
        if (lo > hi) continue;
        const double shift = std::clamp(
            -(mx * dx + my * dy + regularization_m2 * (load[i] - load[j])) /
            (dx * dx + dy * dy + 2. * regularization_m2), lo, hi);
        load[i] += shift;
        load[j] -= shift;
        mx += shift * dx;
        my += shift * dy;
      }
    }
  }
  auto result = target;
  for (std::size_t i = 0; i < kLegCount; ++i) {
    const double before = target[3*i + 2];
    if (load[i] < before) {
      // Preserve friction feasibility when reducing the normal.
      result[3*i] *= load[i] / before;
      result[3*i + 1] *= load[i] / before;
    }
    result[3*i + 2] = load[i];
  }
  return result;
}

// Shift only the unsupported part of a weak third foot's reference back to
// the established diagonal. Moving whole vectors preserves the force sum and
// friction pyramid. These are soft targets, never a change to contact bounds.
inline ContactForces UnloadWeakTripodFoot(ContactForces target, std::size_t weak,
    const std::array<double, kLegCount>& caps, double weight_n) {
  if (weak >= kLegCount || !(weight_n > 0.)) return target;
  const auto a = weak == 0 || weak == 3 ? 1u : 0u;
  const auto b = 3u - a;
  const double normal = target[3 * weak + 2];
  const double share = std::min({.5 * (normal - .05 * weight_n),
      caps[a] - target[3 * a + 2], caps[b] - target[3 * b + 2]});
  if (!(share > 0.)) return target;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const double delta = target[3 * weak + axis] * (share / normal);
    target[3 * weak + axis] -= 2. * delta;
    target[3 * a + axis] += delta;
    target[3 * b + axis] += delta;
  }
  return target;
}

// One interpolation factor preserves the friction cone and normal-force
// bounds when both endpoints are feasible for the current support set.
inline ContactForces SlewContactForceReference(
    const ContactForces& previous, const ContactForces& target, double max_component_step) {
  if (!(max_component_step > 0.0)) return previous;
  ContactForces result;
  double peak = max_component_step;
  for (std::size_t i = 0; i < target.size(); ++i) {
    peak = std::max(peak, std::abs(target[i] - previous[i]));
  }
  const double fraction = max_component_step / peak;
  for (std::size_t i = 0; i < target.size(); ++i) {
    result[i] = (1.0 - fraction) * previous[i] + fraction * target[i];
  }
  return result;
}

}  // namespace custom_dog_control
