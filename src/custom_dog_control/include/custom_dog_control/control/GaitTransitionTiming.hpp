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

// The same [stance, diagonal, stance] can mean either a pending first step
// or an overlap mid-stride. Only the latter needs the extra diagonal.
inline double GaitTransitionTime(GaitRequest request, std::size_t next_event,
                                 const std::vector<double>& times,
                                 const std::vector<std::size_t>& modes,
                                 double now, double horizon_end) {
  if (request == GaitRequest::Stance && next_event + 2 < modes.size() &&
      modes[next_event] == kStanceMode && IsTrotMode(modes[next_event + 1]) &&
      modes[next_event + 2] == kStanceMode) {
    ++next_event;
  }
  return next_event < times.size() ? times[next_event]
                                   : now + std::min(0.05, 0.25 * (horizon_end - now));
}

}  // namespace custom_dog_control
