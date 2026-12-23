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

// Read only this transaction. Do not splice partial replies across retries.
// Callers must still check the header, CRC, ID, mode, values and motor error.
inline Attempt Transfer(int fd, const std::uint8_t* tx, std::uint8_t* rx,
                        std::int64_t start, std::int64_t deadline) {
  Attempt a;
  a.start_ns = a.wake_ns = start;
  const auto finish = [&](Result r) {
    a.result = r;
    return a;
  };
  if (tx) {
    if (NowNs() >= deadline) return finish(Result::Budget);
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
