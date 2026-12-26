#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

enum class GaitRequest { Stance, Trot, TrotFlRr, CancelStart };

inline bool IsTrotRequest(GaitRequest request) {
  return request == GaitRequest::Trot || request == GaitRequest::TrotFlRr;
}

// The first diagonal is part of the atomic request. Mirror a right sidestep
// relative to a left one, without retiming an already running contact plan.
inline GaitRequest TrotStartRequest(const VelocityCommand& intent) {
  return -intent.vy > std::abs(intent.vx) ? GaitRequest::TrotFlRr : GaitRequest::Trot;
}

inline bool SameGaitRequest(GaitRequest current, GaitRequest next) {
  return current == next || (IsTrotRequest(current) && IsTrotRequest(next));
}

// Extend an overlap by replacing its upcoming lift-off with stance. If the
// replacement policy may arrive after lift-off, keep that swing until landing.
// A start cancellation still removes the pending first lift immediately.
inline double GaitTransitionTime(GaitRequest request, std::size_t next_event,
                                 const std::vector<double>& times,
                                 const std::vector<std::size_t>& modes,
                                 double now, double horizon_end, double frequency_hz) {
  // The request can take one solver period to reach this point. Reserve one
  // more for the solve and half for delivery to the control loop. At 50 Hz
  // the full budget fits the 50 ms overlap (20 + 20 + 10 ms).
  const double policy_lead_s = 1.5 / frequency_hz;
  if (request == GaitRequest::Stance && next_event < times.size() && next_event < modes.size()) {
    // A short overlap can already be committed before the current swing
    // lands. In both phases the deadline is the next lift, not touchdown.
    const auto lift = next_event + (IsTrotMode(modes[next_event]) ? 1 : 0);
    if (lift + 1 < times.size() && lift + 2 < modes.size() &&
        modes[lift] == kStanceMode && IsTrotMode(modes[lift + 1]) &&
        modes[lift + 2] == kStanceMode && times[lift] - now + 1e-6 < policy_lead_s) {
      next_event = lift + 1;
    }
  }
  return next_event < times.size() ? times[next_event]
                                   : now + std::min(0.05, 0.25 * (horizon_end - now));
}

}  // namespace custom_dog_control
