#pragma once
#include "custom_dog_control/control/StanceLoadBalance.hpp"

namespace custom_dog_control {

struct TransferResult {
  ContactForces force{};
  double target_n{}, missing_n{};
};

// Allocate the missing normal force on a diagonal. At fixed total the two
// unknowns reduce to one bounded scalar. Minimize the change in roll/pitch
// moments about the measured base with a small per-foot continuity penalty.
inline std::optional<TransferResult> RedistributeTrotLoad(
    const ContactForces& feasible, const ContactForces& nominal,
    const ContactForces& previous, const StanceFeet& feet,
    const std::array<double, 4>& caps, unsigned next,
    double weight, double correction) noexcept {
  if ((next != 6 && next != 9) || !std::isfinite(weight) || weight <= 0 ||
      !std::isfinite(correction) || correction < 0) return std::nullopt;
  TransferResult out{feasible};
  double total = 0, request = 0;
  std::array<double, 4> room{};
  for (int i = 0; i < 4; ++i) {
    const int z = 3*i+2;
    for (int j = 0; j < 3; ++j)
      if (!std::isfinite(feet[i][j]) || !std::isfinite(feasible[3*i+j]) ||
          !std::isfinite(previous[3*i+j]) || !std::isfinite(nominal[3*i+j])) return std::nullopt;
    if (std::isnan(caps[i]) || feasible[z] < 0 || feasible[z] > caps[i]) return std::nullopt;
    total += feasible[z];
    request += nominal[z];
    room[i] = std::max(0., std::min(weight, caps[i]) - feasible[z]);
  }
  if (!std::isfinite(total) || !std::isfinite(request)) return std::nullopt;
  out.target_n = std::clamp(request, std::max(0., weight-correction), weight+correction);
  // Preserve feasible policy corrections. Only replace lost load, never
  // shrink a foot's friction margin by subtracting its normal force.
  out.missing_n = std::max(0., out.target_n-total);
  auto add = [&](int a, int b) {
    const double sum = std::min(out.missing_n, room[a]+room[b]);
    if (sum <= 0) return;
    constexpr double penalty = 0.0004;  // equivalent 2 cm moment arm
    double num = penalty * (out.force[3*a+2] - previous[3*a+2] -
        out.force[3*b+2] + previous[3*b+2] - sum);
    double den = 2*penalty;
    for (int j = 0; j < 2; ++j) {
      const double arm = feet[a][j]-feet[b][j];
      double moment = feet[b][j]*sum;
      for (int i = 0; i < 4; ++i)
        moment += feet[i][j]*(out.force[3*i+2]-previous[3*i+2]);
      num += arm*moment;
      den += arm*arm;
    }
    const double hi = std::min(sum, room[a]);
    const double x = std::clamp(-num/den, std::min(hi, std::max(0., sum-room[b])), hi);
    out.force[3*a+2] += x;
    out.force[3*b+2] += sum-x;
    out.missing_n -= sum;
  };
  // Newly planned feet have zero headroom at touchdown. The retiring
  // diagonal's time-dependent caps enforce unloading before lift-off.
  if (next == 9) { add(1,2); add(0,3); }
  else { add(0,3); add(1,2); }
  return out;
}
}  // namespace custom_dog_control
