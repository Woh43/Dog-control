#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

struct FootVerticalKinematics {
  // Relative to the base translation, expressed along the world vertical.
  std::array<double, kLegCount> height_m{};
  std::array<double, kLegCount> velocity_mps{};
  bool valid = false;
  std::array<std::array<double, 2>, kLegCount> horizontal_m{};
  std::array<std::array<double, 2>, kLegCount> horizontal_velocity_mps{};
  bool horizontal_valid = false;
  std::optional<std::array<double, 2>> com_xy;
  double rear_knee_clearance_m = std::numeric_limits<double>::quiet_NaN();
};

using GroundSlope = std::array<double, 2>;

// Store a world-frame slope only. The base translation and the absolute plane
// height change during Trot, so the stop re-anchors the plane to its old feet.
class StanceGroundPlaneReference {
 public:
  void Reset() { *this = {}; }

  void Observe(const FootVerticalKinematics& feet, double dt, bool qualified_quiet_stance) {
    const auto sample = qualified_quiet_stance && std::isfinite(dt) && dt > 0.0
        ? Fit(feet) : std::nullopt;
    if (!sample) {
      Reset();
      return;
    }
    if (anchor_ && std::hypot((*sample)[0] - (*anchor_)[0], (*sample)[1] - (*anchor_)[1]) > .015) {
      Reset();
    }
    const double step = std::min(.004, dt);
    // The encoder speed estimate occasionally spikes even with unchanged
    // geometry. Spend evidence on those samples, never learn from them.
    for (std::size_t i = 0; i < kLegCount; ++i) {
      const auto& v = feet.horizontal_velocity_mps[i];
      if (std::hypot(v[0], v[1], feet.velocity_mps[i]) > .08) {
        elapsed_ = std::max(0., elapsed_ - step);
        return;
      }
    }
    if (!anchor_) {
      anchor_ = sample;
      filtered_ = *sample;
    }
    const double alpha = step / (.04 + step);
    for (std::size_t j = 0; j < 2; ++j) filtered_[j] += alpha * ((*sample)[j] - filtered_[j]);
    elapsed_ = std::min(.20, elapsed_ + step);
  }

  std::optional<GroundSlope> slope() const {
    return elapsed_ >= .20 ? std::optional<GroundSlope>(filtered_) : std::nullopt;
  }

  bool consistentWith(const GroundSlope& slope) const {
    return anchor_ && std::hypot((*anchor_)[0] - slope[0], (*anchor_)[1] - slope[1]) <= .015;
  }

 private:
  static std::optional<GroundSlope> Fit(const FootVerticalKinematics& feet) {
    if (!feet.valid || !feet.horizontal_valid) return std::nullopt;
    const auto& xy = feet.horizontal_m;
    std::array<double, 3> center{};
    for (std::size_t i = 0; i < kLegCount; ++i) {
      const auto& v = feet.horizontal_velocity_mps[i];
      if (!(std::hypot(v[0], v[1], feet.velocity_mps[i]) <= .16)) return std::nullopt;
      center[0] += xy[i][0] / kLegCount;
      center[1] += xy[i][1] / kLegCount;
      center[2] += feet.height_m[i] / kLegCount;
      const auto& b = xy[(i + 1) % kLegCount];
      const auto& c = xy[(i + 2) % kLegCount];
      const double area2 = (b[0] - xy[i][0]) * (c[1] - xy[i][1]) -
                           (b[1] - xy[i][1]) * (c[0] - xy[i][0]);
      if (!(std::abs(area2) >= .01)) return std::nullopt;
    }
    // Least-squares fit centered at the four-foot centroid.
    double xx = 0., yy = 0., cross = 0., xz = 0., yz = 0.;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      const double x = xy[i][0] - center[0], y = xy[i][1] - center[1];
      const double z = feet.height_m[i] - center[2];
      xx += x * x;
      yy += y * y;
      cross += x * y;
      xz += x * z;
      yz += y * z;
    }
    const double det = xx * yy - cross * cross;
    if (!(det > 0.)) return std::nullopt;
    const GroundSlope slope{(yy * xz - cross * yz) / det, (xx * yz - cross * xz) / det};
    if (!(std::hypot(slope[0], slope[1]) <= .15)) return std::nullopt;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      const double z = center[2] + slope[0] * (xy[i][0] - center[0]) +
                       slope[1] * (xy[i][1] - center[1]);
      if (!(std::abs(feet.height_m[i] - z) <= .006)) return std::nullopt;
    }
    return slope;
  }

  std::optional<GroundSlope> anchor_;
  GroundSlope filtered_{};
  double elapsed_ = 0.;
};

// A stop request may arrive partway through a swing. Start from zero correction
// on that sample, without changing the scheduled contacts or estimator trust.
struct StopSwingDescent {
  // Independent of the short vertical correction at the end of a swing.
  bool nominal_step = false;
  std::size_t mode = kStanceMode;
  double elapsed_s = 0.;
  double depth_m = 0.;
  double speed_mps = 0.;

  void Update(bool stopping, const PolicySample& policy, double dt) {
    constexpr double window = .100;
    if (!stopping || !policy.valid || !IsTrotMode(policy.mode) ||
        (policy.mode | policy.next_contact_mode) != kStanceMode ||
        !(policy.time_to_contact_change_s >= 0. && policy.time_to_contact_change_s <= window) ||
        !std::isfinite(dt) || dt <= 0.) {
      *this = {};
      return;
    }
    if (mode != policy.mode) {
      *this = {};
      mode = policy.mode;
      return;
    }
    elapsed_s = std::min(window, elapsed_s + std::min(dt, .004));
    // Finish the bounded correction before contact, even when the
    // policy's last sample arrives a few ticks before the transition.
    constexpr double duration = .080;
    const double u = std::min(1., elapsed_s / duration);
    constexpr double depth = .0115;  // peak correction speed 0.216 m/s
    depth_m = depth * u * u * (3. - 2. * u);
    speed_mps = depth * 6. * u * (1. - u) / duration;
  }
};

struct StanceContactTransferOutput {
  StopSwingDescent descent;
  bool attitude_ok = false;
  double min_return_ratio = 0.;
  double deficient_s = 0.;
  bool redistribute = false;
  std::optional<std::array<std::array<double, 3>, kLegCount>> feet_relative_to_com;
  bool active = false;
  bool complete = false;
  std::optional<std::size_t> priority_leg;
  double qp_load_ratio = 0.;
  double supported_s = 0.;
  double weak_tripod_s = 0.;
  std::array<double, kLegCount> tracking_assist{};
  std::array<double, kLegCount> probe_evidence_s{};
  std::array<double, kLegCount> tripod_evidence_s{};
  bool attitude_rebalance = false;

  // This is a bounded change to the sampled spring term, before the
  // normal motor budget. Never increase a hip or an established support.
  double LandingKp(std::size_t joint, double kp, double error) const {
    const auto leg = joint / kJointsPerLeg;
    if (!active || joint % kJointsPerLeg == 0 || tracking_assist[leg] <= 0. ||
        !std::isfinite(error) || kp <= 0. || kp >= 200.) return kp;
    const double increase = std::min({.20 * kp, 1. / std::max(.001, std::abs(error)), 200. - kp});
    return kp + tracking_assist[leg] * increase;
  }
  std::size_t previous_contact_mode = kStanceMode;
  std::array<double, kLegCount> load_fraction{};
  // Limited WBC test load. Excluded from estimator trust and stop completion.
  std::array<double, kLegCount> probe_fraction{};
  // Signed residuals for pending feet only. Never measured contact forces.
  std::array<double, kLegCount> gap_m{}, speed_error_mps{};
  std::array<unsigned, kLegCount> qualification{};  // 0 prior, 1 invalid, 2 support,
  // 3 height, 4 speed, 5 settling, 6 loading, 7 qualified, 8 probing
  // Position and velocity along world Z, relative to base translation.
  std::array<std::optional<std::pair<double, double>>, kLegCount> landing_vertical_reference{};

  std::size_t contactMode() const {
    std::size_t mode = 0;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (load_fraction[leg] > 0.0) mode |= (8U >> leg);
    }
    return mode;
  }

  std::size_t wbcContactMode() const {
    auto mode = contactMode();
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (probe_fraction[leg] > 0.0) mode |= (8U >> leg);
    }
    return mode;
  }
};

// Stop-only transfer. This tests consistency with the existing support
// geometry, which is inferred from joint encoders and IMU on level ground.
// It does not detect actual touchdown.
class StanceContactTransfer {
 public:
  void Reset() { *this = {}; }
  void PrepareLanding(bool stopping, const PolicySample& policy, double dt, bool nominal_step = false) {
    output_.descent.Update(stopping && !output_.active, policy, dt);
    output_.descent.nominal_step = nominal_step && !output_.active && IsTrotMode(policy.mode);
  }
  void ForgetGroundSlope() {
    ground_slope_.reset();
    diagonal_probe_ = {};
  }

  void Start(std::size_t previous_contact_mode, std::optional<GroundSlope> ground = std::nullopt,
             bool verify_load = false) {
    Reset();
    if (!IsTrotMode(previous_contact_mode)) return;
    if (ground && std::hypot((*ground)[0], (*ground)[1]) <= .15) ground_slope_ = ground;
    verify_load_ = verify_load;
    output_.active = true;
    output_.previous_contact_mode = previous_contact_mode;
    const auto supports = ContactFlags(previous_contact_mode);
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      output_.load_fraction[leg] = supports[leg] ? 1.0 : 0.0;
    }
  }

  // Check the solved load, never the requested load. This is an additional
  // model consistency check, not contact evidence for the estimator.
  void ObserveSolution(bool valid, const std::array<double, kLegCount>& normal_n,
                       double weight_n, double dt,
                       const std::array<double, kLegCount>& tracking_error = {},
                       const std::array<bool, kLegCount>& quiet_residual = {},
                       const std::array<bool, kLegCount>& corroborated = {}) {
    if (!verify_load_ || !output_.active || output_.complete) return;
    double total = 0.;
    for (const double force : normal_n) total += force;
    valid &= std::isfinite(total) && std::isfinite(weight_n) && weight_n > 0. &&
        std::isfinite(dt) && dt > 0.;
    output_.qp_load_ratio = valid ? total / weight_n : 0.;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      // The probe is only a model load. Require an independent stationary
      // foot and joint residual before using the boundary hysteresis.
      probe_response_[leg] = valid && dt <= .012 && quiet_residual[leg] &&
          output_.qp_load_ratio >= .85 && normal_n[leg] >= .035 * weight_n &&
          (output_.probe_fraction[leg] >= kMaxProbeFraction || output_.load_fraction[leg] == 1.);
      tripod_response_[leg] = probe_response_[leg] && corroborated[leg] &&
          output_.qp_load_ratio <= 1.25 && tracking_error[leg] <= .18;
      stalled_[leg] = valid && dt <= .012 && quiet_residual[leg] &&
          tracking_error[leg] >= .035 && tracking_error[leg] <= .18;
    }
    // The other returning leg is on the wrong side of the old diagonal
    // to support the COM alone. Do not keep assigning it a large load
    // when the solver repeatedly gives it almost no normal force.
    bool weak = false;
    if (valid && output_.priority_leg && output_.qp_load_ratio < .85) {
      const auto missing = *output_.priority_leg;
      const auto other = 3 - missing;
      weak = output_.load_fraction[missing] == 0. && output_.load_fraction[other] == 1. &&
          normal_n[other] < .02 * weight_n;
    }
    output_.weak_tripod_s = weak ? std::min(.040, output_.weak_tripod_s + std::min(dt, .004)) : 0.;
    const auto original = ContactFlags(output_.previous_contact_mode);
    // Rebalance the known supports as soon as the COM stays outside the
    // available tripod. The force slew and unverified-foot caps still apply.
    const bool missing = valid && output_.priority_leg &&
        output_.load_fraction[*output_.priority_leg] == 0.;
    off_center_s_ = missing ? std::min(.024, off_center_s_ + std::min(dt, .004)) : 0.;
    output_.redistribute |= off_center_s_ >= .024;
    double returning = std::numeric_limits<double>::infinity();
    bool unloaded = false;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (!original[leg]) returning = std::min(returning, normal_n[leg]);
      if (output_.load_fraction[leg] == 1. && normal_n[leg] < .02 * weight_n) unloaded = true;
    }
    output_.min_return_ratio = valid ? returning / weight_n : 0.;
    const bool deficient = valid && (output_.qp_load_ratio < .85 || unloaded);
    output_.deficient_s = deficient ? std::min(.012, output_.deficient_s + std::min(dt, .004)) : 0.;
    // Keep balancing until the transfer finishes, even if one solve recovers.
    output_.redistribute |= output_.deficient_s >= .012;
    output_.supported_s = valid && AllQualified() && !deficient && output_.attitude_ok
        ? std::min(.012, output_.supported_s + std::min(dt, .004)) : 0.;
  }

  // Carry only the geometrically qualified part of an uninterrupted, loaded
  // overlap. Recheck the current sample and collect fresh QP evidence in stance.
  void ContinueOverlap(const StanceContactTransfer& overlap) {
    const auto& prior = overlap.output_;
    if (!verify_load_ || !output_.active || !prior.active || !prior.attitude_ok ||
        prior.previous_contact_mode != output_.previous_contact_mode ||
        prior.qp_load_ratio < .85 || prior.min_return_ratio < .02) return;
    const auto original = ContactFlags(output_.previous_contact_mode);
    for (std::size_t i = 0; i < kLegCount; ++i) {
      if (original[i] || !overlap.consistent_time_[i]) continue;
      consistent_time_[i] = overlap.consistent_time_[i];
      output_.load_fraction[i] = prior.load_fraction[i];
    }
  }

  void Advance(const FootVerticalKinematics& feet, double dt, bool quiet_for_probe = false,
               bool attitude_ok = false, bool attitude_warning = false, bool allow_completion = true) {
    if (!output_.active || output_.complete) return;
    output_.attitude_ok = attitude_ok && std::isfinite(dt) && dt > 0.;
    if (verify_load_ && attitude_warning) {
      // Request the existing force-limited allocation on this WBC tick.
      // Do not promote a returning foot or wait for the QP deficit timer.
      output_.attitude_rebalance = output_.redistribute = true;
    }
    if (!output_.attitude_ok) output_.supported_s = 0.;
    if (!(dt > 0. && dt <= .012)) {
      output_.probe_evidence_s.fill(0.);
      output_.tripod_evidence_s.fill(0.);
      tripod_response_.fill(false);
      stalled_.fill(false);
      probe_response_.fill(false);
      plane_stable_ = false;
      plane_stable_time_ = 0.;
      output_.supported_s = 0.;
      output_.attitude_ok = false;
      // A delayed but finite kinematic sample still counts once on
      // the original geometry path, never as an interval of probe evidence.
      if (!std::isfinite(dt) || dt <= 0.) return;
    }
    constexpr double settle_time_s = 0.008;  // Two typical 250 Hz updates.
    constexpr double load_ramp_s = 0.032;
    constexpr double max_height_error_m = 0.015;
    constexpr double max_velocity_error_mps = 0.25;
    constexpr double max_landing_position_error_m = 0.025;
    constexpr double max_landing_speed_mps = 0.22;
    constexpr double landing_velocity_gain = 5.0;
    constexpr double max_probe_speed_mps = 0.06;
    constexpr double plane_settle_s = 0.10;
    constexpr double plane_release_s = 0.06;
    constexpr double max_plane_slope_change = 0.025;
    constexpr double probe_height_m = 0.015;
    constexpr double confirmed_plane_height_m = 0.008;
    // A delayed update supplied only one kinematic sample.
    const double observed_step = std::min(dt, 0.004);

    const auto original = ContactFlags(output_.previous_contact_mode);
    if (verify_load_) {
      const auto priority = PriorityLeg(feet, original);
      if (priority != output_.priority_leg) {
        output_.weak_tripod_s = 0.;
        off_center_s_ = 0.;
      }
      output_.priority_leg = priority;
    }
    const bool valid = feet.valid && std::all_of(feet.height_m.begin(), feet.height_m.end(),
        [](double value) { return std::isfinite(value); }) &&
        std::all_of(feet.velocity_mps.begin(), feet.velocity_mps.end(),
        [](double value) { return std::isfinite(value); });
    output_.feet_relative_to_com.reset();
    if (verify_load_ && valid && feet.horizontal_valid && feet.com_xy) {
      auto& arms = output_.feet_relative_to_com.emplace();
      for (std::size_t i = 0; i < kLegCount; ++i) {
        arms[i] = {feet.horizontal_m[i][0] - (*feet.com_xy)[0],
                   feet.horizontal_m[i][1] - (*feet.com_xy)[1], feet.height_m[i]};
      }
    }
    double support_height = 0.0;
    double support_velocity = 0.0;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (!original[leg]) continue;
      support_height += 0.5 * feet.height_m[leg];
      support_velocity += 0.5 * feet.velocity_mps[leg];
    }
    bool consistent_support = valid;
    std::size_t lower_support = kLegCount;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (!original[leg]) continue;
      if (lower_support == kLegCount || feet.height_m[leg] < feet.height_m[lower_support]) {
        lower_support = leg;
      }
      if (!(std::abs(feet.height_m[leg] - support_height) <= max_height_error_m &&
            std::abs(feet.velocity_mps[leg] - support_velocity) <= max_velocity_error_mps)) {
        consistent_support = false;
      }
    }
    const auto plane = valid && quiet_for_probe ? FitSupportPlane(feet) : std::nullopt;
    const auto sloped = valid && support_height - feet.height_m[lower_support] > max_height_error_m
        ? ProjectDiagonal(feet, original) : std::nullopt;
    // A moderate slope can put a landing foot above the 15 mm flat gate
    // even while the two original feet still pass their consistency check.
    const auto paired = consistent_support ? ProjectDiagonal(feet, original) : std::nullopt;
    const auto recovery_plane = valid && quiet_for_probe && !consistent_support
        ? FindDiagonalProbePlane(feet, original, lower_support, sloped) : std::nullopt;
    const auto diagonal_candidate = diagonal_probe_.Advance(recovery_plane, original, output_, observed_step);
    if (!plane || plane->pending_leg != plane_pending_leg_ ||
        std::hypot(plane->slope[0] - plane_slope_[0], plane->slope[1] - plane_slope_[1]) >
            max_plane_slope_change) {
      plane_stable_time_ = 0.0;
      plane_stable_ = false;
      plane_pending_leg_ = plane ? plane->pending_leg : kLegCount;
      if (plane) plane_slope_ = plane->slope;
    }
    if (plane) {
      // Intermittent velocity noise spends recent evidence. A change of
      // support or plane above invalidates it immediately.
      plane_stable_time_ = std::clamp(plane_stable_time_ +
          (plane->support_speeds_consistent ? observed_step : -observed_step), 0.0, plane_settle_s);
      plane_stable_ = plane_stable_time_ >= (plane_stable_ ? plane_release_s : plane_settle_s);
    }
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (original[leg]) continue;
      const bool use_plane = plane && plane->pending_leg == leg && plane_stable_;
      const double unknown = std::numeric_limits<double>::quiet_NaN();
      output_.gap_m[leg] = !valid ? unknown : use_plane ? plane->gap_m :
          feet.height_m[leg] - feet.height_m[lower_support];
      output_.speed_error_mps[leg] = !valid ? unknown : use_plane ? plane->relative_velocity_mps :
          feet.velocity_mps[leg] - support_velocity;
      const bool tripod_probe = use_plane && plane->support_speeds_consistent &&
          std::abs(plane->gap_m) <= probe_height_m &&
          std::abs(plane->relative_velocity_mps) <= max_probe_speed_mps;
      bool another_probe_active = false;
      for (std::size_t other = 0; other < kLegCount; ++other) {
        another_probe_active |= other != leg && output_.probe_fraction[other] > 0.0;
      }
      const bool probe_eligible = !another_probe_active && (tripod_probe || diagonal_candidate == leg);
      auto& probe = output_.probe_fraction[leg];
      const double probe_step = (kMaxProbeFraction / load_ramp_s) * observed_step;
      probe = probe_eligible && output_.load_fraction[leg] < 1.0
          ? std::min(kMaxProbeFraction, probe + probe_step) : std::max(0.0, probe - probe_step);
      auto& evidence = output_.probe_evidence_s[leg];
      const bool near_plane = verify_load_ && tripod_probe && output_.attitude_ok &&
          std::abs(plane->gap_m) <= .0085 && std::abs(plane->relative_velocity_mps) <= .025;
      const bool verifying = near_plane && output_.load_fraction[leg] >= 1.;
      const bool responsive = near_plane && probe_response_[leg] && (probe >= kMaxProbeFraction || verifying);
      probe_response_[leg] = false;  // a solved sample counts once
      evidence = responsive ? std::min(.120, evidence + observed_step) : 0.;
      // A stationary loaded sole can remain ~10 mm above the fitted tripod.
      // Keep the ordinary geometry gate. Only a stalled, independently
      // corroborated probe may use the wider band. Never qualify by timeout.
      auto& tripod_s = output_.tripod_evidence_s[leg];
      const bool loading = output_.load_fraction[leg] > 0.;
      const bool supported_probe = verify_load_ && tripod_probe && output_.attitude_ok &&
          !attitude_warning && plane->gap_m >= 0. && plane->gap_m <= .012 &&
          std::abs(plane->relative_velocity_mps) <= .035 && tripod_response_[leg] &&
          (probe >= kMaxProbeFraction || output_.load_fraction[leg] >= 1.) &&
          (loading || (stalled_[leg] && assist_used_s_[leg] >= .060));
      tripod_response_[leg] = false;
      tripod_s = supported_probe ? std::min(.20, tripod_s + observed_step) : 0.;
      const bool plane_confirmed = tripod_probe && (probe >= kMaxProbeFraction || verifying ||
          (loading && tripod_s >= .20)) &&
          (std::abs(plane->gap_m) <= confirmed_plane_height_m || evidence >= .120 || tripod_s >= .20);
      const bool original_consistent = consistent_support &&
          std::abs(feet.height_m[leg] - feet.height_m[lower_support]) <= max_height_error_m &&
          std::abs(feet.velocity_mps[leg] - support_velocity) <= max_velocity_error_mps;
      // Retain a fully accepted third foot when the anchored three-foot
      // geometry remains stable. This path cannot raise a foot's trust.
      const bool retained_support = plane && plane_stable_ && plane->support_speeds_consistent &&
          plane->pending_leg != leg && output_.load_fraction[leg] >= 1.0;
      const bool consistent = original_consistent || plane_confirmed ||
          (paired && paired->corroborated && paired->near[leg]) ||
          (sloped && sloped->both_near) || diagonal_probe_.confirmed[leg] || retained_support;
      output_.qualification[leg] = !valid ? 1u :
          consistent ? (output_.load_fraction[leg] >= 1. ? 7u :
                        consistent_time_[leg] + observed_step < settle_time_s ? 5u : 6u) :
          probe > 0. ? 8u : !consistent_support ? 2u :
          std::abs(output_.gap_m[leg]) > max_height_error_m ? 3u : 4u;
      consistent_time_[leg] = consistent
          ? std::min(settle_time_s, consistent_time_[leg] + observed_step) : 0.0;
      const double fraction_step = observed_step / load_ramp_s;
      if (!consistent) {
        output_.load_fraction[leg] = std::max(0.0, output_.load_fraction[leg] - fraction_step);
      } else if (consistent_time_[leg] >= settle_time_s) {
        output_.load_fraction[leg] = std::min(1.0, output_.load_fraction[leg] + fraction_step);
      }
      // A stalled returning leg can remain ~25 mm above the lower sole
      // even when the old diagonal disagrees. No extra search depth, load
      // or estimator trust. Limit each assist to one short window per stop.
      const bool lagging = verify_load_ && valid && output_.priority_leg == leg &&
          !consistent && output_.load_fraction[leg] == 0. && probe == 0. &&
          output_.gap_m[leg] > max_height_error_m && output_.gap_m[leg] < .060 &&
          std::abs(output_.speed_error_mps[leg]) <= .15;
      // A slow returning foot can stall inside the original 15 mm
      // gate. Reuse the capped, time-limited spring assistance only for
      // sustained error on that foot, never an established support.
      const bool probe_stall = verify_load_ && tripod_probe && output_.attitude_ok &&
          probe >= kMaxProbeFraction && !consistent && stalled_[leg] &&
          output_.load_fraction[leg] == 0. && plane->gap_m > confirmed_plane_height_m &&
          std::abs(plane->relative_velocity_mps) <= .025;
      stalled_[leg] = false;
      auto& dwell = lag_s_[leg];
      dwell = (lagging || probe_stall) ? std::min(.024, dwell + observed_step) : 0.;
      auto& assist = output_.tracking_assist[leg];
      const bool activate = dwell >= .024 && assist_used_s_[leg] < .32;
      if (activate) assist_used_s_[leg] += observed_step;
      assist = valid ? std::clamp(assist + (activate ? observed_step / .060 : -observed_step / .024),
                                  0., 1.) : 0.;
      if (valid && output_.load_fraction[leg] < 1.0) {
        // The lower old support is a conservative landing height on level ground.
        // A foot already this low receives a hold reference, including while
        // the geometry gate is withholding load. Do not lift it toward MPC's
        // nominal stance geometry or chase an unbounded position error.
        // A small search depth still allows the bounded leg reference to
        // approach the ground when the fitted support plane is slightly high.
        double gap = feet.height_m[leg] - feet.height_m[lower_support];
        double target_velocity = support_velocity;
        if (use_plane) {
          gap = plane->vertical_gap_m + .005;
        } else if (recovery_plane && diagonal_candidate == leg) {
          gap = recovery_plane->gap_m[leg] + .005;
          target_velocity = recovery_plane->vertical_velocity_mps[leg];
        } else if (sloped) {
          gap = sloped->gap_m[leg];
          target_velocity = sloped->vertical_velocity_mps[leg];
        }
        // If both returning feet are still unloaded during an attitude
        // brake, the priority leg can track the lower sole with a persistent
        // gap. Use the existing search allowance, tapered by the assist.
        // Never add it to another plane correction or infer contact from it.
        if (attitude_warning && lagging && consistent_support && !consistent &&
            !use_plane && !recovery_plane && !sloped && output_.load_fraction[3 - leg] == 0.) {
          gap += .005 * assist;
        }
        gap = std::max(0.0, gap);
        // If the COM is outside the other tripod, bring the missing foot
        // down first. Never deepen the search or bypass contact qualification.
        const bool priority = output_.priority_leg == leg && (consistent_support || assist > 0.) &&
            gap > max_height_error_m && output_.load_fraction[leg] == 0.;
        const double gain = priority ? 8.0 : landing_velocity_gain;
        output_.landing_vertical_reference[leg] = std::make_pair(
            feet.height_m[leg] - std::min(gap, max_landing_position_error_m),
            std::clamp(target_velocity - gain * gap,
                       -max_landing_speed_mps, max_landing_speed_mps));
      } else {
        output_.landing_vertical_reference[leg].reset();
      }
    }
    if (!AllQualified()) output_.supported_s = 0.;
    if (output_.priority_leg && (output_.load_fraction[*output_.priority_leg] > 0. ||
        output_.load_fraction[3 - *output_.priority_leg] < 1.)) output_.weak_tripod_s = 0.;
    output_.complete = allow_completion && AllQualified() && (!verify_load_ || output_.supported_s >= .012);
  }

  const StanceContactTransferOutput& output() const { return output_; }

 private:
  bool AllQualified() const {
    return std::all_of(output_.load_fraction.begin(), output_.load_fraction.end(),
                       [](double fraction) { return fraction >= 1.; });
  }

  static std::optional<std::size_t> PriorityLeg(const FootVerticalKinematics& feet,
      const std::array<bool, kLegCount>& original) {
    if (!feet.valid || !feet.horizontal_valid || !feet.com_xy) return std::nullopt;
    const auto& xy = feet.horizontal_m;
    const auto& a = xy[original[0] ? 0 : 1];
    const auto& b = xy[original[0] ? 3 : 2];
    const double dx = b[0] - a[0], dy = b[1] - a[1], length = std::hypot(dx, dy);
    if (!(length > .10)) return std::nullopt;
    const auto distance = [&](const auto& point) {
      return (dx * (point[1] - a[1]) - dy * (point[0] - a[0])) / length;
    };
    const double offset = distance(*feet.com_xy);
    const std::size_t front = original[0] ? 1 : 0, rear = 3 - front;
    const double f = distance(xy[front]), r = distance(xy[rear]);
    if (!(std::abs(offset) > .020 && f * r < 0. && std::min(std::abs(f), std::abs(r)) > .03))
      return std::nullopt;
    return offset * f > 0. ? front : rear;
  }

  bool verify_load_ = false;
  double off_center_s_ = 0.;
  std::array<double, kLegCount> lag_s_{}, assist_used_s_{};
  std::array<bool, kLegCount> probe_response_{}, stalled_{}, tripod_response_{};
  static constexpr double kMaxProbeFraction = 0.05;

  struct DiagonalProjection {
    std::array<double, kLegCount> gap_m{};
    std::array<double, kLegCount> vertical_velocity_mps{};
    bool both_near = true;
    bool corroborated = false;
    std::array<bool, kLegCount> near{};
  };

  struct DiagonalProbePlane {
    std::size_t anchor;
    std::array<double, 3> anchor_position_m;
    std::array<double, 3> old_offset_m;
    std::array<double, kLegCount> gap_m{};
    std::array<double, kLegCount> normal_speed_mps{};
    std::array<std::array<double, 2>, kLegCount> horizontal_velocity_mps{};
    std::array<double, kLegCount> vertical_velocity_mps{};
  };

  struct DiagonalProbe {
    std::optional<DiagonalProbePlane> anchor_sample;
    double anchor_time_s = 0.0;
    std::optional<std::size_t> leg;
    std::size_t next_leg = 0;
    double start_gap_m = 0.0;
    double attempt_time_s = 0.0;
    double settled_time_s = 0.0;
    std::array<bool, kLegCount> confirmed{};
    std::array<double, kLegCount> filtered_normal_speed_mps{};
    std::array<std::array<double, 2>, kLegCount> filtered_horizontal_velocity_mps{};

    std::optional<std::size_t> Advance(const std::optional<DiagonalProbePlane>& plane,
        const std::array<bool, kLegCount>& original, const StanceContactTransferOutput& output,
        double dt) {
      if (!plane) {
        *this = {};
        return std::nullopt;
      }
      const auto displacement = [](const std::array<double, 3>& current, const std::array<double, 3>& initial) {
        return std::hypot(current[0] - initial[0], current[1] - initial[1], current[2] - initial[2]);
      };
      // Verify old support over a window of positions. An encoder
      // speed outlier can be much larger than the displacement it implies.
      if (!anchor_sample || anchor_sample->anchor != plane->anchor ||
          displacement(plane->old_offset_m, anchor_sample->old_offset_m) > .005 ||
          displacement(plane->anchor_position_m, anchor_sample->anchor_position_m) > .008) {
        *this = {};
        anchor_sample = plane;
        filtered_normal_speed_mps = plane->normal_speed_mps;
        filtered_horizontal_velocity_mps = plane->horizontal_velocity_mps;
      }
      anchor_time_s = std::min(.080, anchor_time_s + dt);
      if (anchor_time_s >= .080) {
        // The positions are expressed relative to base translation and so
        // share a slow drift during the vertical recovery. Keep checking
        // their relative displacement and track only this common offset.
        const double anchor_alpha = dt / (.080 + dt);
        for (std::size_t axis = 0; axis < 3; ++axis) {
          anchor_sample->anchor_position_m[axis] += anchor_alpha *
              (plane->anchor_position_m[axis] - anchor_sample->anchor_position_m[axis]);
        }
      }
      const double alpha = dt / (.020 + dt);
      const auto speeds_match = [&](std::size_t foot, double max_normal_speed) {
        return std::abs(plane->normal_speed_mps[foot]) <= .18 &&
            std::hypot(plane->horizontal_velocity_mps[foot][0], plane->horizontal_velocity_mps[foot][1]) <= .18 &&
            std::abs(filtered_normal_speed_mps[foot]) <= max_normal_speed &&
            std::hypot(filtered_horizontal_velocity_mps[foot][0], filtered_horizontal_velocity_mps[foot][1]) <= .08;
      };
      const auto quiet_near = [&](std::size_t foot) {
        return std::abs(plane->gap_m[foot]) <= .006 && speeds_match(foot, .04);
      };
      for (std::size_t foot = 0; foot < kLegCount; ++foot) {
        filtered_normal_speed_mps[foot] += alpha *
            (plane->normal_speed_mps[foot] - filtered_normal_speed_mps[foot]);
        for (std::size_t axis = 0; axis < 2; ++axis) {
          filtered_horizontal_velocity_mps[foot][axis] += alpha *
              (plane->horizontal_velocity_mps[foot][axis] - filtered_horizontal_velocity_mps[foot][axis]);
        }
        confirmed[foot] &= quiet_near(foot);
      }
      const auto eligible = [&](std::size_t foot) {
        return !original[foot] && !confirmed[foot] && output.load_fraction[foot] == 0.0 &&
            plane->gap_m[foot] >= -.006 && plane->gap_m[foot] <= .015 &&
            speeds_match(foot, .08);
      };
      if (leg && (!eligible(*leg) || attempt_time_s >= .30)) {
        next_leg = (*leg + 1) % kLegCount;
        leg.reset();
      }
      if (!leg && anchor_time_s >= .080 &&
          std::none_of(output.probe_fraction.begin(), output.probe_fraction.end(),
                       [](double weight) { return weight > 0.0; })) {
        // Prioritize only on the first attempt. Preserve the existing
        // rotation on timeout so neither candidate can starve the other.
        const auto first = attempt_time_s == 0. ? output.priority_leg.value_or(next_leg) : next_leg;
        for (std::size_t offset = 0; offset < kLegCount; ++offset) {
          const auto foot = (first + offset) % kLegCount;
          if (!eligible(foot)) continue;
          leg = foot;
          start_gap_m = plane->gap_m[foot];
          attempt_time_s = settled_time_s = 0.0;
          break;
        }
      }
      if (leg) {
        attempt_time_s += dt;
        // The continued downwards search must produce a measurable approach,
        // followed by a stable foot near the plane while the soft load is held.
        const bool responding = output.probe_fraction[*leg] >= kMaxProbeFraction && quiet_near(*leg) &&
            start_gap_m - plane->gap_m[*leg] >= .002;
        settled_time_s = responding ? settled_time_s + dt : 0.0;
        if (settled_time_s >= .024) confirmed[*leg] = true;
      }
      return leg;
    }
  };

  // A remembered slope can be translated using the lowest old support. With
  // no slope, the level-ground landing model uses the lower stationary leg as
  // a tentative height. Require persistent agreement between the old feet's
  // motion; a candidate's own position never defines its reference plane.
  std::optional<DiagonalProbePlane> FindDiagonalProbePlane(const FootVerticalKinematics& feet,
      const std::array<bool, kLegCount>& original, std::size_t lower,
      const std::optional<DiagonalProjection>& sloped) const {
    if (!feet.horizontal_valid || (ground_slope_ && !sloped)) return std::nullopt;
    std::size_t upper = 0;
    while (upper < kLegCount && (!original[upper] || upper == lower)) ++upper;
    if (upper == kLegCount) return std::nullopt;
    const double separation = feet.height_m[upper] - feet.height_m[lower];
    if (!(separation > .030 && separation <= .055)) return std::nullopt;
    const auto slope = ground_slope_.value_or(GroundSlope{});
    const auto dot = [&](const std::array<double, 2>& xy) { return slope[0] * xy[0] + slope[1] * xy[1]; };
    const double anchor_height = feet.height_m[lower] - dot(feet.horizontal_m[lower]);
    const double anchor_speed = feet.velocity_mps[lower] - dot(feet.horizontal_velocity_mps[lower]);
    const double normal = std::hypot(1.0, std::hypot(slope[0], slope[1]));
    const auto& anchor = feet.horizontal_m[lower];
    const auto& high = feet.horizontal_m[upper];
    const auto& anchor_velocity = feet.horizontal_velocity_mps[lower];
    if (!(std::hypot(anchor_velocity[0], anchor_velocity[1], anchor_speed) <= .25)) return std::nullopt;
    DiagonalProbePlane plane{lower, {anchor[0], anchor[1], feet.height_m[lower]},
                             {high[0] - anchor[0], high[1] - anchor[1], separation}};
    for (std::size_t foot = 0; foot < kLegCount; ++foot) {
      const auto& velocity = feet.horizontal_velocity_mps[foot];
      const double slope_rate = dot(velocity);
      plane.gap_m[foot] = feet.height_m[foot] - dot(feet.horizontal_m[foot]) - anchor_height;
      plane.vertical_velocity_mps[foot] = anchor_speed + slope_rate;
      plane.normal_speed_mps[foot] = (feet.velocity_mps[foot] - plane.vertical_velocity_mps[foot]) / normal;
      plane.horizontal_velocity_mps[foot] = {velocity[0] - anchor_velocity[0], velocity[1] - anchor_velocity[1]};
    }
    const auto& old_relative_speed = plane.horizontal_velocity_mps[upper];
    if (!(std::hypot(old_relative_speed[0], old_relative_speed[1], plane.normal_speed_mps[upper]) <= .30)) {
      return std::nullopt;
    }
    return plane;
  }

  // On an inclined surface the old diagonal can have different world heights.
  // Require both incoming feet to corroborate the plane before granting load.
  std::optional<DiagonalProjection> ProjectDiagonal(
      const FootVerticalKinematics& feet, const std::array<bool, kLegCount>& original) const {
    if (!ground_slope_ || !feet.horizontal_valid) return std::nullopt;
    const auto gradient = [&](const std::array<double, 2>& xy) {
      return (*ground_slope_)[0] * xy[0] + (*ground_slope_)[1] * xy[1];
    };
    std::array<double, kLegCount> h{}, v{}, xy_rate{};
    std::array<std::size_t, 2> support{};
    std::size_t count = 0;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      h[i] = feet.height_m[i] - gradient(feet.horizontal_m[i]);
      xy_rate[i] = gradient(feet.horizontal_velocity_mps[i]);
      v[i] = feet.velocity_mps[i] - xy_rate[i];
      if (!std::isfinite(h[i]) || !std::isfinite(v[i])) return std::nullopt;
      if (original[i]) support[count++] = i;
    }
    const auto a = support[0], b = support[1];
    if (std::abs(h[a] - h[b]) > .015 || std::abs(v[a] - v[b]) > .18 ||
        std::abs(feet.velocity_mps[a] - feet.velocity_mps[b]) > .50) return std::nullopt;
    const double low = std::min(h[a], h[b]);
    const double old_velocity = (v[a] + v[b]) * .5;
    DiagonalProjection projection;
    projection.corroborated = std::abs(h[a] - h[b]) <= .006;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      if (original[i]) continue;
      projection.gap_m[i] = h[i] - low;
      projection.vertical_velocity_mps[i] = old_velocity + xy_rate[i];
      const bool slow = std::abs(v[i] - old_velocity) <= .12;
      const bool projected_near = slow && std::abs(projection.gap_m[i]) <= .010;
      projection.both_near &= projected_near;
      const auto& xy = feet.horizontal_velocity_mps;
      const double speed_xy = std::hypot(xy[i][0] - .5 * (xy[a][0] + xy[b][0]),
                                         xy[i][1] - .5 * (xy[a][1] + xy[b][1]));
      projection.near[i] = projected_near && speed_xy <= .12;
      // A second foot may corroborate a landing without itself earning
      // projected contact. It must agree with both height tests in that case.
      const bool flat_near =
          std::abs(feet.height_m[i] - std::min(feet.height_m[a], feet.height_m[b])) <= .015 &&
          std::abs(feet.velocity_mps[i] - .5 * (feet.velocity_mps[a] + feet.velocity_mps[b])) <= .12;
      projection.corroborated &= speed_xy <= .25 && (projected_near ||
          (flat_near && slow && std::abs(projection.gap_m[i]) <= .015));
    }
    return projection;
  }

  struct SupportPlane {
    std::size_t pending_leg;
    GroundSlope slope;
    double vertical_gap_m;
    double gap_m;
    double relative_velocity_mps;
    bool support_speeds_consistent;
  };

  std::optional<SupportPlane> FitSupportPlane(const FootVerticalKinematics& feet) const {
    if (!feet.horizontal_valid) return std::nullopt;
    std::array<std::size_t, kLegCount> support{};
    std::size_t count = 0, pending = kLegCount;
    // During the final 12 ms QP check, keep fitting the original tripod
    // from fresh feedback. The fourth foot must not fit its own ground.
    const bool verifying = verify_load_ && plane_stable_ && AllQualified();
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (output_.load_fraction[leg] >= 1.0 && !(verifying && leg == plane_pending_leg_))
        support[count++] = leg;
      else pending = leg;
    }
    if (count != 3) return std::nullopt;
    const auto a = support[0], b = support[1], c = support[2];
    const auto& xy = feet.horizontal_m;
    const double ux = xy[b][0] - xy[a][0], uy = xy[b][1] - xy[a][1];
    const double vx = xy[c][0] - xy[a][0], vy = xy[c][1] - xy[a][1];
    const double det = ux * vy - uy * vx;
    if (!std::isfinite(det) || std::abs(det) < 0.01) return std::nullopt;
    const double uz = feet.height_m[b] - feet.height_m[a], vz = feet.height_m[c] - feet.height_m[a];
    const double sx = (uz * vy - uy * vz) / det;
    const double sy = (ux * vz - uz * vx) / det;
    if (!(std::hypot(sx, sy) <= 0.15)) return std::nullopt;
    const auto normal_speed = [&](std::size_t leg) {
      return feet.velocity_mps[leg] - sx * feet.horizontal_velocity_mps[leg][0] -
          sy * feet.horizontal_velocity_mps[leg][1];
    };
    const double va = normal_speed(a), vb = normal_speed(b), vc = normal_speed(c);
    if (!std::isfinite(va) || !std::isfinite(vb) || !std::isfinite(vc)) return std::nullopt;
    const double spread = std::max({va, vb, vc}) - std::min({va, vb, vc});
    const double z = feet.height_m[a] + sx * (xy[pending][0] - xy[a][0]) +
        sy * (xy[pending][1] - xy[a][1]);
    const double gap = feet.height_m[pending] - z;
    const double normal = std::hypot(1.0, std::hypot(sx, sy));
    const double speed = (normal_speed(pending) - (va + vb + vc) / 3.0) / normal;
    if (!std::isfinite(gap) || !std::isfinite(speed)) return std::nullopt;
    return SupportPlane{pending, {sx, sy}, gap, gap / normal, speed, spread <= 0.08};
  }

  StanceContactTransferOutput output_;
  std::optional<GroundSlope> ground_slope_;
  DiagonalProbe diagonal_probe_;
  std::array<double, kLegCount> consistent_time_{};
  double plane_stable_time_ = 0.0;
  bool plane_stable_ = false;
  std::size_t plane_pending_leg_ = kLegCount;
  GroundSlope plane_slope_{};
};

}  // namespace custom_dog_control
