#pragma once

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <pthread.h>
#include <sched.h>

namespace custom_dog_control::scheduling {

// Set only for the hardware controller manager by real.launch.py. The
// installed prefix verifies FIFO permission and drops privileges before exec.
inline bool IoFirst() {
  const char* value = std::getenv("CUSTOM_DOG_IO_FIRST");
  return value && std::strcmp(value, "1") == 0;
}

constexpr int kIoPriority = 45;  // Below controller_manager's FIFO 50.

inline void ConfigureIoWorker(pthread_t thread, const char* leg) {
  char name[16];
  std::snprintf(name, sizeof(name), "qr-io-%s", leg);
  (void)pthread_setname_np(thread, name);
  sched_param param{};
  param.sched_priority = kIoPriority;
  const int error = pthread_setschedparam(thread, SCHED_FIFO, &param);
  if (error != 0) {
    std::fprintf(stderr, "[WARN] [control RT] %s FIFO %d failed: %s\n",
                 name, kIoPriority, std::strerror(error));
  }
}

// Keep the periodic grid across small overruns. A past deadline starts the
// next solve immediately, with at most one fifth of a period to recover.
// After a full missed period discard the old phase entirely.
inline std::chrono::steady_clock::time_point BoundedSolverDeadline(
    std::chrono::steady_clock::time_point nominal,
    std::chrono::steady_clock::time_point start,
    std::chrono::steady_clock::time_point finish,
    std::chrono::steady_clock::duration period) {
  if (finish >= nominal + period) return finish;
  const auto margin = std::min(period / 5, std::chrono::duration_cast<
      std::chrono::steady_clock::duration>(std::chrono::milliseconds(4)));
  return std::max({nominal, finish - margin, start + (period - margin)});
}

// Call only on a dedicated thread. A thread created during activation can
// inherit FIFO 50 from the manager. Long solves must yield to IO and TTY work.
// Keep the full inherited CPU mask so SQP can migrate when IO preempts it.
inline void ConfigureSolverThread(const char* name) {
  (void)pthread_setname_np(pthread_self(), name);
  sched_param param{};
  if (sched_setscheduler(0, SCHED_OTHER, &param) != 0) {
    std::fprintf(stderr, "[WARN] [control RT] %s SCHED_OTHER failed: %s\n", name, std::strerror(errno));
  }
}

}  // namespace custom_dog_control::scheduling
