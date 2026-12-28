#pragma once

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>

namespace custom_dog_control {

// Simulation only. Isolate the commanded episode from the stand-up peak.
// Sampling is at physics rate, independent of ROS trace decimation.
class SimulationPeak {
 public:
  SimulationPeak() {
    if (const char* value = std::getenv("CUSTOM_DOG_TUNING_START_MS")) {
      start_ms_ = std::atoi(value);
    }
  }

  void Observe(int ms, std::size_t joint, double ratio) {
    if (start_ms_ <= 0 || ms < start_ms_ || ratio <= peak_) return;
    peak_ = ratio;
    peak_ms_ = ms;
    joint_ = joint;
  }

  void Report(int ms) {
    if (start_ms_ <= 0 || ms < next_ms_ || ms < start_ms_) return;
    next_ms_ = ms + 100;
    std::fprintf(stderr, "Tuning motor peak: end_ms=%d peak_ms=%d joint=%zu ratio=%.10f\n",
                 ms, peak_ms_, joint_, peak_);
  }

 private:
  int start_ms_ = 0, next_ms_ = 0, peak_ms_ = 0;
  std::size_t joint_ = 0;
  double peak_ = 0.0;
};

}  // namespace custom_dog_control
