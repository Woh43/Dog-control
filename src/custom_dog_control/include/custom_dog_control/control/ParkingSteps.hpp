#pragma once

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

// Count lift-offs, not elapsed half periods. The first, partially completed
// swing still carries the old moving target. Request stance during the
// second new swing: the gait scheduler inserts it at the next landing.
class ParkingSteps {
 public:
  void Reset() { *this = {}; }
  bool active() const { return active_; }
  unsigned count() const { return count_; }
  bool nominal(std::size_t mode) const {
    return active_ && count_ && mode == diagonal_;
  }

  void Observe(std::size_t mode, std::size_t last_wbc_diagonal) {
    if (!active_) {
      active_ = true;
      diagonal_ = IsTrotMode(mode) ? mode : last_wbc_diagonal;
      return;
    }
    // Ignore the short four-foot overlap, repeated policies and any
    // diagonal the WBC has not yet executed.
    if (!IsTrotMode(mode) || mode == diagonal_ || last_wbc_diagonal != diagonal_) return;
    diagonal_ = mode;
    if (count_ < 2) ++count_;
  }

 private:
  bool active_ = false;
  unsigned count_ = 0;
  std::size_t diagonal_ = kStanceMode;
};

}  // namespace custom_dog_control
