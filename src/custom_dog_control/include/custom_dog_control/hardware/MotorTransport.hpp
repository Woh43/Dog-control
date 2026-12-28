#pragma once

#include "custom_dog_control/hardware/MotorIoEvent.hpp"
#include <atomic>
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace custom_dog_control::motor_io {

// The tty is configured by the SDK. Read and write using the exclusive
// nonblocking ownership descriptor so byte counts and deadlines are visible.
inline std::int64_t NowNs() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
constexpr std::int64_t kResponseNs = 2'000'000;
constexpr std::int64_t kExtraNs = 600'000;
constexpr std::int64_t kRoundNs = 3'250'000;
// A queued hip/thigh reply can only be consumed if the remaining
// transactions still fit in one 250 Hz period. No extra polling or resend.
constexpr std::int64_t kQueuedPrefixRoundNs = 4'000'000;
constexpr std::int64_t kReserveNs = 300'000;
// One isolated host scheduling overrun can cross a 4 ms tick. Keep the
// oldest sample within the same 6 ms freshness limit used at round entry.
// Only the last pending reply can use this time, never a new transmission.
constexpr std::int64_t kQueuedPacketNs = 5'500'000;
constexpr std::int64_t kQueuedRoundNs = 6'000'000;
static_assert(kQueuedRoundNs - kQueuedPacketNs >= 500'000);
constexpr unsigned kCleanRounds = 25;

enum class Result : std::uint8_t {
  Complete = 1, Timeout, Partial, Late, WriteError, ReadError, Stale, Excess, Budget
};

struct Attempt {
  Result result = Result::Timeout;
  std::uint8_t bytes = 0, queued = 255;  // 255 if FIONREAD unavailable
  int poll_result = 0, error = 0;
  std::int64_t start_ns = 0, wake_ns = 0;
};

struct Exchange {
  Attempt first{}, second{};
  bool retried = false, drained = false;
  const Attempt& last() const { return retried || drained ? second : first; }

  // Existing 160-byte MotorPacketRecord, previously zero reserved tail.
  // Old traces have marker 0. Both queue samples precede read/flush.
  std::array<std::uint8_t, 7> Encode() const {
    const auto us = std::clamp<std::int64_t>((first.wake_ns - first.start_ns) / 1000, 0, 65535);
    return {static_cast<std::uint8_t>(static_cast<unsigned>(first.result) |
                (retried ? 16 : 0) | (drained ? 32 : 0) |
                (first.poll_result > 0 ? 64 : 0) | (first.poll_result < 0 ? 128 : 0)),
            static_cast<std::uint8_t>(first.bytes | (last().bytes == 16 ? 32 : 0)),
            first.queued, static_cast<std::uint8_t>(us),
            static_cast<std::uint8_t>(us >> 8),
            static_cast<std::uint8_t>(static_cast<unsigned>(last().result) |
                                      ((last().bytes & 15) << 4)),
            last().queued};
  }
};

// One resend for the entire robot. Simultaneous full, queued replies
// on independent ports can all be consumed within the same bounded round.
enum class Action { Fail, ReadQueued, AcceptRead, Resend };
inline Action RecoveryAction(const Attempt& first, int queued, std::int64_t remaining_ns,
                             std::atomic<bool>& resend_claimed) {
  if (remaining_ns <= 0 || (first.result != Result::Timeout && first.result != Result::Late))
    return Action::Fail;
  if (first.bytes == 0 && queued == 16) return Action::ReadQueued;
  if (first.bytes == 16 && queued == 0) return Action::AcceptRead;
  if (!first.bytes && !first.queued && queued == 0 && remaining_ns >= 300'000 &&
      !resend_claimed.exchange(true)) return Action::Resend;
  return Action::Fail;
}

inline Event Classify(const Exchange& exchange, bool valid, int error) {
  switch (exchange.last().result) {
    case Result::Complete:
      if (!valid) return Event::InvalidFrame;
      if (error) return Event::DeviceError;
      if (exchange.retried) return Event::RetryRecovered;
      return exchange.drained ? Event::LateRecovered : Event::None;
    case Result::Timeout: return exchange.retried ? Event::RetryFailed : Event::NoResponse;
    case Result::Partial: return Event::PartialResponse;
    case Result::Late:
    case Result::Budget: return Event::Deadline;
    default: return Event::TransportError;
  }
}

inline int Queued(int fd) {
  int n = 0;
  return ::ioctl(fd, FIONREAD, &n) == 0 ? n : -1;
}
inline std::uint8_t Count(int n) {
  return n < 0 ? 255 : static_cast<std::uint8_t>(std::min(n, 254));
}

inline bool IsQueuedReply(const Attempt& first) {
  return first.result == Result::Late && first.poll_result > 0 &&
      first.bytes == 0 && first.queued == 16;
}

inline bool IsQueuedTail(const Attempt& first, int joint) {
  return joint == 2 && IsQueuedReply(first);
}

inline std::int64_t PrefixDeadline(std::int64_t round_deadline, int remaining) {
  return round_deadline + (kQueuedPrefixRoundNs - kRoundNs) - remaining * kReserveNs;
}

inline std::int64_t QueuedDeadline(const Attempt& first, std::int64_t round_deadline) {
  return std::min(first.start_ns + kQueuedPacketNs, round_deadline + (kQueuedRoundNs - kRoundNs));
}

// fd is the exclusive nonblocking port. No polling, sleeping, resending
// or accumulating fragments. A late wake does not establish frame validity.
inline Attempt ReadReadyFrame(int fd, std::uint8_t* rx, std::int64_t deadline) {
  Attempt a;
  a.start_ns = a.wake_ns = NowNs();
  if (a.start_ns >= deadline) {
    a.result = Result::Budget;
    return a;
  }
  const int queued = Queued(fd);
  a.queued = Count(queued);
  if (queued != 16) {
    a.result = queued < 0 ? Result::ReadError : queued > 16 ? Result::Excess : Result::Partial;
    return a;
  }
  const auto n = ::read(fd, rx, 16);
  a.bytes = n > 0 ? static_cast<std::uint8_t>(n) : 0;
  const int remaining = Queued(fd);
  a.wake_ns = NowNs();
  if (n < 0 || remaining < 0) a.result = Result::ReadError;
  else if (n != 16) a.result = Result::Partial;
  else if (remaining) a.result = Result::Excess;
  else a.result = a.wake_ns <= deadline ? Result::Complete : Result::Budget;
  return a;
}

// Above the regular recovery budget every exception must be a verified
// immediate read. Only all-final-frame recoveries may cross the 4 ms tick.
inline bool RecoveryInBudget(std::int64_t checked, std::int64_t round_deadline,
                             const std::array<Status, 12>& events,
                             const std::array<bool, 4>& ready_tail,
                             const std::array<bool, 4>& ready_prefix = {}) {
  if (checked <= round_deadline) return true;
  if (checked - round_deadline > kQueuedRoundNs - kRoundNs) return false;
  bool drained = false;
  for (std::size_t i = 0; i < events.size(); ++i) {
    if (events[i].event == Event::None) continue;
    if (events[i].event != Event::LateRecovered) return false;
    if (i % 3 == 2) {
      if (!ready_tail[i / 3]) return false;
    } else if (!ready_prefix[i / 3] || checked > PrefixDeadline(round_deadline, 0)) {
      return false;
    }
    drained = true;
  }
  return drained;
}

// Read only this transaction. Do not splice partial replies across retries.
// Callers must still check the header, CRC, ID, mode, values and motor error.
inline Attempt Transfer(int fd, const std::uint8_t* tx, std::uint8_t* rx,
                        std::int64_t start, std::int64_t deadline,
                        std::int64_t latest_tx = INT64_MAX) {
  Attempt a;
  a.start_ns = a.wake_ns = start;
  const auto finish = [&](Result r) {
    a.result = r;
    return a;
  };
  if (tx) {
    if (NowNs() >= std::min(deadline, latest_tx)) return finish(Result::Budget);
    const auto written = ::write(fd, tx, 17);
    if (written != 17) {
      a.error = written < 0 ? errno : EIO;
      return finish(Result::WriteError);
    }
  }
  while (a.bytes < 16) {
    const auto left = deadline - NowNs();
    if (left <= 0) {
      a.wake_ns = NowNs();
      a.queued = Count(Queued(fd));
      if (a.queued == 255) return finish(Result::ReadError);
      if (a.queued > 16 - a.bytes) return finish(Result::Excess);
      return finish(a.bytes || (a.queued && a.queued < 16) ? Result::Partial : Result::Late);
    }
    const timespec wait{0, static_cast<long>(left)};
    pollfd p{fd, POLLIN, 0};
    a.poll_result = ::ppoll(&p, 1, &wait, nullptr);
    const int error = errno;
    a.wake_ns = NowNs();
    if (a.poll_result < 0 && error == EINTR) continue;
    const int queued = Queued(fd);
    a.queued = Count(queued);
    if (a.poll_result < 0 || queued < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      a.error = a.poll_result < 0 ? error : (queued < 0 ? errno : EIO);
      return finish(Result::ReadError);
    }
    if (queued > 16 - a.bytes) return finish(Result::Excess);
    if (a.poll_result == 0 || a.wake_ns > deadline) {
      return finish(a.bytes || (queued > 0 && queued < 16) ? Result::Partial :
                    (queued == 16 ? Result::Late : Result::Timeout));
    }
    const auto n = ::read(fd, rx + a.bytes, 16 - a.bytes);
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
    if (n <= 0) {
      a.error = n < 0 ? errno : EIO;
      return finish(Result::ReadError);
    }
    a.bytes += static_cast<std::uint8_t>(n);
  }
  return finish(NowNs() <= deadline ? Result::Complete : Result::Late);
}
}  // namespace custom_dog_control::motor_io
