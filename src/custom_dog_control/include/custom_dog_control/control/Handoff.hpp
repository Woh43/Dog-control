#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

// Only connect two opposite diagonal phases through planned four-foot support.
// Never borrow histories from parking, start-up or a failed solve.
struct Handoff {
  std::size_t diagonal{};
  std::size_t destination{};

  // Preview changes the cost on the current supporting feet only. It never
  // anticipates contact or extends the hard envelope of a loaded foot.
  double preview(std::size_t mode, std::size_t next, double seconds_left, double window) const {
    if (!IsTrotMode(mode) || mode != diagonal || next != kStanceMode ||
        !(window > 0.) || !(seconds_left >= 0.) || seconds_left >= window) return 0.;
    const double u = std::min(1., 2.*(1. - seconds_left/window));
    return u*u*(3. - 2.*u);
  }

  bool update(std::size_t mode, std::size_t next, bool overlap) {
    const bool entering = IsTrotMode(mode) && mode == destination;
    if (mode == kStanceMode && overlap && IsTrotMode(diagonal) &&
        IsTrotMode(next) && next != diagonal) {
      destination = next;
      return true;
    }
    destination = 0;
    diagonal = IsTrotMode(mode) ? mode : 0;
    return entering;
  }
};

// Change only the share of the new diagonal. Project the desired normal
// split onto both pairs' available capacity, retaining the within-pair load
// difference where feasible. Clip shear only if the friction pyramid shrinks.
inline void ShapeHandoff(std::array<double, 12>& f, const std::array<double, 4>& cap,
                         std::size_t next, double phase, double blend, double mu) {
  if (!(blend > 0.) || !IsTrotMode(next) || !std::isfinite(phase)) return;
  const double u = std::clamp(phase, 0., 1.);
  const double share = u*u*u*(10. + u*(-15. + 6.*u));
  const int a = ContactFlags(next)[0] ? 0 : 1;
  const int b = 1 - a;
  const double incoming = f[3*a+2] + f[3*(3-a)+2];
  const double total = incoming + f[3*b+2] + f[3*(3-b)+2];
  const double lo = std::max(0., total - (cap[b] + cap[3-b]));
  const double hi = std::min(total, cap[a] + cap[3-a]);
  if (lo > hi) return;
  const double target = std::clamp(incoming + blend*(share*total - incoming), lo, hi);
  auto split = [&](int i, double sum) {
    const int j = 3-i;
    const double upper = std::min(sum, cap[i]);
    const double lower = std::min(upper, std::max(0., sum-cap[j]));
    const double first = std::clamp(0.5*(sum + f[3*i+2] - f[3*j+2]), lower, upper);
    f[3*i+2] = first;
    f[3*j+2] = std::min(sum-first, cap[j]);
  };
  split(a, target);
  split(b, total-target);
  for (int i = 0; i < 12; i += 3) {
    const double limit = mu*f[i+2];
    f[i] = std::clamp(f[i], -limit, limit);
    f[i+1] = std::clamp(f[i+1], -limit, limit);
  }
}

}  // namespace custom_dog_control
