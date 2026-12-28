// Exercise the production hardware plugin through four in-process PTYs only.
// FOC packets are decoded here; no physical UART or actuator is opened.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <linux/serial.h>
#include <limits>
#include <iostream>
#include <mutex>
#include <poll.h>
#include <sched.h>
#include <sstream>
#include <pty.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "custom_dog_control/hardware/UnitreeSystemInterface.hpp"

// The actuator SDK uses a hardware-only custom-baud ioctl even for a PTY.
// Emulate that configuration for /dev/pts only; other descriptors always use
// the genuine kernel ioctl. This symbol is local to this test executable.
extern "C" int ioctl(int fd, unsigned long request, ...) noexcept {
  if (request == TIOCEXCL || request == TIOCNXCL) {
    return static_cast<int>(::syscall(SYS_ioctl, fd, request, 0));
  }
  va_list arguments;
  va_start(arguments, request);
  void* argument = va_arg(arguments, void*);
  va_end(arguments);
  char path[64]{};
  char target[256]{};
  std::snprintf(path, sizeof(path), "/proc/self/fd/%d", fd);
  const auto length = ::readlink(path, target, sizeof(target) - 1);
  if (length > 0 && std::strncmp(target, "/dev/pts/", 9) == 0) {
    if (request == TIOCGSERIAL) {
      auto* serial = static_cast<serial_struct*>(argument);
      std::memset(serial, 0, sizeof(*serial));
      serial->type = PORT_16550A;
      serial->baud_base = 4000000;
      serial->custom_divisor = 1;
      return 0;
    }
    if (request == TIOCSSERIAL) return 0;
  }
  return static_cast<int>(::syscall(SYS_ioctl, fd, request, argument));
}

namespace custom_dog_control {
namespace {
using namespace std::chrono_literals;

std::uint16_t Crc(const std::uint8_t* bytes, std::size_t count) {
  std::uint16_t crc = 0;
  for (std::size_t i = 0; i < count; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = crc & 1 ? (crc >> 1) ^ 0x8408 : crc >> 1;
    }
  }
  return crc;
}

// Optional test-only placement: emulate UART hardware independently of the
// controller's cores (RK3588: DOG_PTY_RESPONDER_CPUS=0-3, test taskset 4-7).
// An unset variable preserves portable tests' inherited scheduler affinity.
std::vector<int> PtyResponderCpus() {
  const char* value = std::getenv("DOG_PTY_RESPONDER_CPUS");
  if (!value || !*value) return {};
  std::stringstream input(value);
  std::string token;
  std::vector<int> cpus;
  while (std::getline(input, token, ',')) {
    int first = -1, last = -1;
    char extra = 0;
    if (std::sscanf(token.c_str(), "%d-%d%c", &first, &last, &extra) != 2) {
      if (std::sscanf(token.c_str(), "%d%c", &first, &extra) != 1) {
        throw std::runtime_error("invalid DOG_PTY_RESPONDER_CPUS");
      }
      last = first;
    }
    if (first < 0 || last < first || last >= CPU_SETSIZE) {
      throw std::runtime_error("DOG_PTY_RESPONDER_CPUS outside supported CPU set");
    }
    for (int cpu = first; cpu <= last; ++cpu) cpus.push_back(cpu);
  }
  if (cpus.empty()) throw std::runtime_error("empty DOG_PTY_RESPONDER_CPUS");
  return cpus;
}

class MotorPtys {
 public:
  using Packet = std::array<std::uint8_t, 17>;
  struct Seen { std::size_t index; Packet packet; };
  MotorPtys() {
    responder_cpus_ = PtyResponderCpus();
    const char* busy = std::getenv("DOG_PTY_BUSY_POLL");
    busy_poll_ = busy && (std::strcmp(busy, "1") == 0 || std::strcmp(busy, "true") == 0);
    if (busy && *busy && !busy_poll_ && std::strcmp(busy, "0") != 0 &&
        std::strcmp(busy, "false") != 0) {
      throw std::runtime_error("DOG_PTY_BUSY_POLL must be 0/1 or false/true");
    }
    // Keep allocator work outside the two-millisecond synthetic UART response.
    history_.reserve(kJointCount * 512);
    for (auto& pending : pending_) pending.reserve(64);
    try {
      for (std::size_t leg = 0; leg < ports.size(); ++leg) {
        int slave = -1;
        char name[128]{};
        if (::openpty(&masters_[leg], &slave, name, nullptr, nullptr) != 0) {
          throw std::runtime_error("openpty failed");
        }
        ports[leg] = name;
        ::close(slave);
        if (ports[leg].rfind("/dev/pts/", 0) != 0) {
          throw std::runtime_error("refusing a physical device");
        }
        ::fcntl(masters_[leg], F_SETFL, O_NONBLOCK);
      }
      // One independent device peer services all UARTs. Four sleeping peers
      // otherwise compete to wake under CFS inside the real SDK's 2 ms limit.
      worker_ = std::thread([this] { Respond(); });
    } catch (...) {
      for (int fd : masters_) if (fd >= 0) ::close(fd);
      throw;
    }
  }
  ~MotorPtys() {
    stopping_.store(true);
    if (worker_.joinable()) worker_.join();
    for (int fd : masters_) if (fd >= 0) ::close(fd);
  }
  std::array<Packet, kJointCount> packets() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return packets_;
  }
  std::vector<Seen> history() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return history_;
  }
  void ClearHistory() {
    std::lock_guard<std::mutex> lock(mutex_);
    history_.clear();
  }
  bool valid() const { return !invalid_.load(); }
  void CorruptReplyFor(int motor) { corrupt_reply_motor_.store(motor); }
  void DropOnce(int motor) { drop_once_.store(motor); }
  void ShortReplyFor(int motor) { short_reply_.store(motor); }
  void DropReplyFor(int motor) { drop_reply_motor_.store(motor); }
  void WrongIdReplyFor(int motor) { wrong_id_reply_motor_.store(motor); }
  void WrongModeReplyFor(int motor) { wrong_mode_reply_motor_.store(motor); }
  void MotorErrorReplyFor(int motor) { motor_error_reply_motor_.store(motor); }
  std::array<std::string, 4> ports;

 private:
  void Process(std::size_t leg) {
    auto& pending = pending_[leg];
    std::uint8_t bytes[512];
    const auto count = ::read(masters_[leg], bytes, sizeof(bytes));
    if (count <= 0) return;
    pending.insert(pending.end(), bytes, bytes + count);
    while (pending.size() >= 17) {
      Packet packet{};
      std::copy_n(pending.begin(), packet.size(), packet.begin());
      pending.erase(pending.begin(), pending.begin() + packet.size());
      const auto id = packet[2] & 0x0f;
      if (packet[0] != 0xfe || packet[1] != 0xee || id >= 3 ||
          Crc(packet.data(), 15) != (packet[15] | (packet[16] << 8))) {
        invalid_.store(true);
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        packets_[leg * 3 + id] = packet;
        history_.push_back({leg * 3 + id, packet});
      }
      int once = static_cast<int>(leg * 3 + id);
      if (drop_once_.compare_exchange_strong(once, -1)) continue;
      if (drop_reply_motor_.load() == static_cast<int>(leg * 3 + id)) continue;
      std::array<std::uint8_t, 16> reply{};
      reply[0] = 0xfd;
      reply[1] = 0xee;
      reply[2] = packet[2] & 0x7f;
      // Nonzero speed makes accidental passive damping visible on the wire.
      reply[5] = 64;
      reply[11] = 30;
      const int motor_index = static_cast<int>(leg * 3 + id);
      if (wrong_id_reply_motor_.load() == motor_index) {
        reply[2] = (reply[2] & 0xf0) | ((id + 1) % 3);
      }
      if (wrong_mode_reply_motor_.load() == motor_index) reply[2] ^= 0x10;
      if (motor_error_reply_motor_.load() == motor_index) reply[12] = 2;
      const auto crc = Crc(reply.data(), 14);
      reply[14] = crc & 0xff;
      reply[15] = crc >> 8;
      if (corrupt_reply_motor_.load() == static_cast<int>(leg * 3 + id)) reply[14] ^= 1;
      const std::size_t size = short_reply_.load() == motor_index ? 7 : reply.size();
      const auto written = ::write(masters_[leg], reply.data(), size);
      if (written != static_cast<ssize_t>(size)) invalid_.store(true);
    }
  }
  void Respond() {
    if (!responder_cpus_.empty()) {
      cpu_set_t requested, actual;
      CPU_ZERO(&requested);
      for (int cpu : responder_cpus_) CPU_SET(cpu, &requested);
      if (::sched_setaffinity(0, sizeof(requested), &requested) != 0 ||
          ::sched_getaffinity(0, sizeof(actual), &actual) != 0) {
        invalid_.store(true);
        std::perror("test PTY responder affinity");
        return;
      }
      std::stringstream recorded;
      for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
        if (CPU_ISSET(cpu, &actual)) recorded << cpu << ',';
      }
      std::cout << "[MotorPtys] single_responder_cpus=" << recorded.str()
                << " busy_poll=" << busy_poll_ << std::endl;
    }
    std::array<pollfd, kLegCount> requests{};
    for (std::size_t leg = 0; leg < requests.size(); ++leg) {
      requests[leg].fd = masters_[leg];
      requests[leg].events = POLLIN;
    }
    while (!stopping_.load()) {
      const auto ready = ::poll(requests.data(), requests.size(), busy_poll_ ? 0 : 2);
      bool serviced = false;
      if (ready > 0) {
        for (std::size_t leg = 0; leg < requests.size(); ++leg) {
          if (requests[leg].revents & POLLIN) { Process(leg); serviced = true; }
        }
      }
      // Optional dedicated-core busy polling models an independently running
      // motor processor. It changes only this test peer, never production IO.
      if (!serviced && !busy_poll_) std::this_thread::sleep_for(50us);
    }
  }
  std::vector<int> responder_cpus_;
  bool busy_poll_ = false;
  std::array<int, 4> masters_{-1, -1, -1, -1};
  std::array<std::vector<std::uint8_t>, kLegCount> pending_;
  std::thread worker_;
  mutable std::mutex mutex_;
  std::array<Packet, kJointCount> packets_{};
  std::vector<Seen> history_;
  std::atomic<bool> stopping_{false}, invalid_{false};
  std::atomic<int> drop_once_{-1}, short_reply_{-1};
  std::atomic<int> corrupt_reply_motor_{-1}, drop_reply_motor_{-1};
  std::atomic<int> wrong_id_reply_motor_{-1}, wrong_mode_reply_motor_{-1};
  std::atomic<int> motor_error_reply_motor_{-1};
};

hardware_interface::HardwareInfo PtyHardwareInfo(
    const std::array<std::string, kLegCount>& ports) {
  hardware_interface::HardwareInfo info;
  info.name = "CustomDogTest";
  info.type = "system";
  info.hardware_parameters = {
      {"fr_port", ports[0]}, {"fl_port", ports[1]},
      {"rr_port", ports[2]}, {"rl_port", ports[3]},
      {"parallel_leg_io", "false"},
      {"command_timeout_s", "0.1"}};
  info.original_xml = "<robot name='gate_test'><link name='base'/>";
  for (const auto& name : kJointNames) {
    hardware_interface::ComponentInfo joint;
    joint.name = std::string(name);
    info.joints.push_back(joint);
    const std::string child = joint.name + "_link";
    info.original_xml += "<link name='" + child + "'/><joint name='" + joint.name +
        "' type='revolute'><parent link='base'/><child link='" + child +
        "'/><axis xyz='0 1 0'/><limit lower='-4' upper='4' effort='23.7' velocity='30'/></joint>";
  }
  info.original_xml += "</robot>";
  return info;
}

class HardwareTraceDirectory {
 public:
  HardwareTraceDirectory() {
    if (const char* previous = std::getenv("CUSTOM_DOG_CYCLE_TRACE_DIR")) {
      had_previous_ = true;
      previous_ = previous;
    }
    char pattern[] = "/tmp/dog_hardware_trace_XXXXXX";
    const char* directory = ::mkdtemp(pattern);
    if (!directory) throw std::runtime_error("trace test mkdtemp failed");
    path = directory;
    if (::setenv("CUSTOM_DOG_CYCLE_TRACE_DIR", path.c_str(), 1) != 0) {
      throw std::runtime_error("trace test setenv failed");
    }
  }
  ~HardwareTraceDirectory() {
    if (had_previous_) ::setenv("CUSTOM_DOG_CYCLE_TRACE_DIR", previous_.c_str(), 1);
    else ::unsetenv("CUSTOM_DOG_CYCLE_TRACE_DIR");
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
  std::filesystem::path path;
 private:
  bool had_previous_ = false;
  std::string previous_;
};

std::vector<diagnostics::HardwareCycleRecord> ReadHardwareTrace(
    const std::filesystem::path& directory) {
  std::vector<std::filesystem::path> paths;
  for (const auto& entry : std::filesystem::directory_iterator(directory)) {
    const auto name = entry.path().filename().string();
    if (name.rfind("hardware", 0) == 0 && entry.path().extension() == ".bin") {
      paths.push_back(entry.path());
    }
  }
  std::sort(paths.begin(), paths.end());
  EXPECT_FALSE(paths.empty());
  std::vector<diagnostics::HardwareCycleRecord> records;
  for (const auto& path : paths) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    const auto bytes = input.tellg();
    if (bytes < static_cast<std::streamoff>(128) ||
        (bytes - static_cast<std::streamoff>(128)) %
            static_cast<std::streamoff>(sizeof(diagnostics::HardwareCycleRecord)) != 0) {
      ADD_FAILURE() << "incomplete hardware trace: " << path;
      continue;
    }
    input.seekg(0);
    diagnostics::CycleTraceHeader header;
    input.read(reinterpret_cast<char*>(&header), sizeof(header));
    EXPECT_EQ(std::memcmp(header.magic, "DGCYCL01", 8), 0);
    EXPECT_EQ(header.type_id, 2u);
    EXPECT_EQ(header.record_size, sizeof(diagnostics::HardwareCycleRecord));
    const auto count = static_cast<std::size_t>(
        (bytes - static_cast<std::streamoff>(128)) /
        static_cast<std::streamoff>(sizeof(diagnostics::HardwareCycleRecord)));
    for (std::size_t i = 0; i < count; ++i) {
      diagnostics::HardwareCycleRecord record;
      input.read(reinterpret_cast<char*>(&record), sizeof(record));
      records.push_back(record);
    }
    diagnostics::CycleTraceFooter footer;
    input.read(reinterpret_cast<char*>(&footer), sizeof(footer));
    EXPECT_TRUE(input.good());
    EXPECT_EQ(std::memcmp(footer.magic, "DGCEND01", 8), 0);
    EXPECT_EQ(footer.io_errors, 0u);
    EXPECT_EQ(footer.dropped_full, 0u);
    EXPECT_EQ(footer.discarded, 0u);
  }
  return records;
}

TEST(UnitreeCycleTrace, SdkTraceMatchesActualPtyPacketsWithoutChangingCommands) {
  for (const bool parallel : {false, true}) {
    SCOPED_TRACE(parallel ? "parallel" : "serial");
    MotorPtys motors;
    DriveParameters parameters;
    parameters.serial_ports = motors.ports;
    parameters.use_parallel_leg_io = parallel;
    IOSDK sdk(parameters);
    sdk.Activate();
    LowLevelState state;
    const LowLevelCommand disabled;
    for (int retry = 0; retry < 10 && !sdk.IsCalibrated(); ++retry) {
      sdk.SendReceive(disabled, state, true);
    }
    ASSERT_TRUE(sdk.IsCalibrated());
    LowLevelCommand command;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      auto& motor = command.motors[i];
      motor.mode = 1;
      motor.position = parameters.calibration_pose[i % 3] + .05F;
      motor.velocity = .1F;
      motor.effort = .75F + .01F * i;
      motor.kp = i % 3 == 2 ? 90.F : 60.F;
      motor.kd = 2.F;
    }
    sdk.SendReceive(command, state, false);
    ASSERT_TRUE(sdk.CommunicationOk());
    const auto untraced_packets = motors.packets();
    sdk.EnableCycleTrace(true);
    sdk.SendReceive(command, state, false);
    ASSERT_TRUE(sdk.CommunicationOk());
    const auto& snapshot = sdk.CycleTraceSnapshot();
    ASSERT_EQ(snapshot.round_count, 1u);
    EXPECT_EQ(snapshot.omitted_rounds, 0u);
    const auto& round = snapshot.rounds[0];
    EXPECT_EQ(round.kind, 1u);
    const auto traced_packets = motors.packets();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto& record = round.motors[i];
      EXPECT_EQ(record.tx, traced_packets[i]);
      EXPECT_EQ(record.tx, untraced_packets[i]);
      EXPECT_EQ(record.flags, 1023u);
      EXPECT_EQ(record.received_id, static_cast<std::int64_t>(i % 3));
      EXPECT_EQ(record.received_mode, 1);
      EXPECT_EQ(record.motor_error, 0);
      EXPECT_LE(round.start_ns, record.sdk_start_ns);
      EXPECT_LE(record.sdk_start_ns, record.sdk_return_ns);
      EXPECT_LE(record.sdk_return_ns, record.parsed_ns);
      EXPECT_LE(record.parsed_ns, round.end_ns);
      EXPECT_EQ(record.rx[0], 0xfd);
      EXPECT_EQ(record.rx[1], 0xee);
      EXPECT_EQ(Crc(record.rx.data(), 14), record.rx[14] | (record.rx[15] << 8));
    }
    sdk.Deactivate();
    EXPECT_TRUE(motors.valid());
  }
}

TEST(UnitreeCycleTrace, CapturesDistinctTransportDecodeIdentityModeAndMotorFailures) {
  MotorPtys motors;
  DriveParameters parameters;
  parameters.serial_ports = motors.ports;
  parameters.use_parallel_leg_io = true;
  IOSDK sdk(parameters);
  sdk.EnableCycleTrace(true);
  sdk.Activate();
  LowLevelState state;
  const LowLevelCommand disabled;
  for (int retry = 0; retry < 10; ++retry) {
    sdk.SendReceive(disabled, state, false);
    if (sdk.CommunicationOk()) break;
  }
  ASSERT_TRUE(sdk.CommunicationOk());
  for (int kind = 0; kind < 5; ++kind) {
    SCOPED_TRACE(kind);
    if (kind == 0) motors.DropReplyFor(5);
    if (kind == 1) motors.CorruptReplyFor(5);
    if (kind == 2) motors.WrongIdReplyFor(5);
    if (kind == 3) motors.WrongModeReplyFor(5);
    if (kind == 4) motors.MotorErrorReplyFor(5);
    sdk.SendReceive(disabled, state, false);
    ASSERT_EQ(sdk.CycleTraceSnapshot().round_count, 1u);
    const auto packet = sdk.CycleTraceSnapshot().rounds[0].motors[5];
    EXPECT_TRUE(packet.flags & 1u);
    EXPECT_FALSE(packet.flags & 512u);
    EXPECT_FALSE(sdk.CommunicationOk());
    EXPECT_EQ(state.motors[5].fault, 0xff);
    if (kind == 0) {
      EXPECT_FALSE(packet.flags & (2u | 4u));
      EXPECT_EQ(packet.received_id, -1);
      EXPECT_EQ(packet.reserved[0] & 15, static_cast<int>(motor_io::Result::Timeout));
      EXPECT_EQ(packet.reserved[0] & 48, 0);
      EXPECT_EQ(packet.reserved[1] & 31, 0);
      EXPECT_EQ(packet.reserved[2], 0);
    } else if (kind == 1) {
      EXPECT_EQ(packet.flags & (2u | 4u), 2u | 4u);
      EXPECT_FALSE(packet.flags & 8u);
      EXPECT_EQ(packet.motor_error, -1);
    } else {
      EXPECT_EQ(packet.flags & (2u | 4u | 8u | 16u), 2u | 4u | 8u | 16u);
      if (kind == 2) {
        EXPECT_FALSE(packet.flags & 32u);
        EXPECT_TRUE(packet.flags & 64u);
      } else if (kind == 3) {
        EXPECT_TRUE(packet.flags & 32u);
        EXPECT_FALSE(packet.flags & 64u);
      } else {
        EXPECT_TRUE(packet.flags & 256u);
        EXPECT_EQ(packet.motor_error, 2);
      }
    }
    motors.DropReplyFor(-1);
    motors.CorruptReplyFor(-1);
    motors.WrongIdReplyFor(-1);
    motors.WrongModeReplyFor(-1);
    motors.MotorErrorReplyFor(-1);
  }
  sdk.Deactivate();
  EXPECT_TRUE(motors.valid());
}

TEST(UnitreeCycleTrace, AlignmentAbortPreservesFirstRoundAndSeparateStopRound) {
  MotorPtys motors;
  DriveParameters parameters;
  parameters.serial_ports = motors.ports;
  parameters.use_parallel_leg_io = true;
  parameters.startup_alignment_enabled = true;
  IOSDK sdk(parameters);
  sdk.EnableCycleTrace(true);
  sdk.Activate();
  LowLevelState state;
  const LowLevelCommand disabled;
  // Establish fresh feedback while alignment remains unarmed.
  for (int retry = 0; retry < 10; ++retry) {
    sdk.SendReceive(disabled, state, false, false);
    if (sdk.CommunicationOk()) break;
  }
  ASSERT_TRUE(sdk.CommunicationOk());
  motors.MotorErrorReplyFor(5);
  sdk.SendReceive(disabled, state, false, true);
  const auto& snapshot = sdk.CycleTraceSnapshot();
  ASSERT_EQ(snapshot.round_count, 2u);
  EXPECT_EQ(snapshot.omitted_rounds, 0u);
  EXPECT_EQ(snapshot.rounds[0].kind, 2u);
  EXPECT_EQ(snapshot.rounds[1].kind, 3u);
  EXPECT_LE(snapshot.rounds[0].end_ns, snapshot.rounds[1].start_ns);
  const auto& first_failure = snapshot.rounds[0].motors[5];
  EXPECT_TRUE(first_failure.flags & 256u);
  EXPECT_FALSE(first_failure.flags & 512u);
  EXPECT_EQ(first_failure.motor_error, 2);
  EXPECT_EQ((snapshot.rounds[0].motors[3].tx[2] >> 4) & 7, 1);
  const auto final_packets = motors.packets();
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const auto& stop = snapshot.rounds[1].motors[i];
    EXPECT_EQ(stop.tx, final_packets[i]);
    EXPECT_EQ((stop.tx[2] >> 4) & 7, 0);
    EXPECT_TRUE(std::all_of(stop.tx.begin() + 3, stop.tx.begin() + 15,
                           [](auto byte) { return byte == 0; }));
  }
  EXPECT_EQ(sdk.StartupAlignmentStage(), StartupAlignment::Stage::ABORTED);
  motors.MotorErrorReplyFor(-1);
  sdk.Deactivate();
  EXPECT_TRUE(motors.valid());
}

TEST(UnitreeCycleTrace, HardwareAssociatesWritesAndRecordsWatchdogAndFailedWrite) {
  HardwareTraceDirectory directory;
  std::array<MotorPtys::Packet, kJointCount> expected_packets{};
  constexpr std::int64_t kWriteTime = 4000000123LL;
  constexpr std::int64_t kNormalReadTime = 4004000123LL;
  constexpr std::int64_t kExpiredReadTime = 5004000123LL;
  constexpr std::int64_t kFailedWriteTime = 6000000123LL;
  constexpr std::int64_t kInactiveReadTime = 6004000123LL;
  {
    MotorPtys motors;
    UnitreeSystemInterface hardware;
    auto info = PtyHardwareInfo(motors.ports);
    info.hardware_parameters["physical_estop_verified"] = "true";
    rclcpp_lifecycle::State lifecycle;
    ASSERT_EQ(hardware.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
    auto commands = hardware.export_command_interfaces();
    auto states = hardware.export_state_interfaces();
    std::vector<std::string> names;
    for (const auto& command : commands) names.push_back(command.get_name());
    const auto set = [&](const std::string& name, double value) {
      for (auto& command : commands) if (command.get_name() == name) {
        command.set_value(value);
        return;
      }
      ADD_FAILURE() << "missing command " << name;
    };
    const auto state = [&](const std::string& name) {
      for (const auto& item : states) if (item.get_name() == name) return item.get_value();
      ADD_FAILURE() << "missing state " << name;
      return -1.;
    };
    const rclcpp::Duration period(0, 4000000);
    ASSERT_EQ(hardware.on_configure(lifecycle), hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(hardware.on_activate(lifecycle), hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(hardware.read(rclcpp::Time(0), period), hardware_interface::return_type::OK);
    ASSERT_EQ(hardware.perform_command_mode_switch(names, {}), hardware_interface::return_type::OK);
    set("custom_dog/calibrate", 1.);
    for (int retry = 0; retry < 10 && state("custom_dog/calibrated") < .5; ++retry) {
      ASSERT_EQ(hardware.write(rclcpp::Time(1000000000LL + retry * 10000000LL), period), hardware_interface::return_type::OK);
      ASSERT_EQ(hardware.read(rclcpp::Time(1004000000LL + retry * 10000000LL), period), hardware_interface::return_type::OK);
    }
    ASSERT_EQ(state("custom_dog/calibrated"), 1.);
    set("custom_dog/calibrate", 0.);
    set("custom_dog/motion_enabled", 1.);
    for (const auto& name : kJointNames) {
      set(std::string(name) + "/position", state(std::string(name) + "/position") + .03);
      set(std::string(name) + "/velocity", .1);
      set(std::string(name) + "/effort", .75);
      set(std::string(name) + "/kp", 10.);
      set(std::string(name) + "/kd", .7);
    }
    ASSERT_EQ(hardware.write(rclcpp::Time(kWriteTime), period), hardware_interface::return_type::OK);
    ASSERT_EQ(hardware.read(rclcpp::Time(kNormalReadTime), period), hardware_interface::return_type::OK);
    ASSERT_EQ(state("custom_dog/communication_ok"), 1.);
    expected_packets = motors.packets();
    std::this_thread::sleep_for(120ms);
    ASSERT_EQ(hardware.read(rclcpp::Time(kExpiredReadTime), period), hardware_interface::return_type::OK);
    set("custom_dog/motion_enabled", std::numeric_limits<double>::quiet_NaN());
    ASSERT_EQ(hardware.write(rclcpp::Time(kFailedWriteTime), period), hardware_interface::return_type::ERROR);
    ASSERT_EQ(hardware.read(rclcpp::Time(kInactiveReadTime), period), hardware_interface::return_type::OK);
    ASSERT_EQ(hardware.on_deactivate(lifecycle), hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_TRUE(motors.valid());
  }  // Hardware recorder joins its writer and appends its footer here.
  const auto records = ReadHardwareTrace(directory.path);
  // Optional evidence export for the independent Python decoder integration.
  // Copy only this fixture's closed regular trace files; production never sees
  // this variable and the portable test leaves no artifacts by default.
  if (const char* configured = std::getenv("CUSTOM_DOG_TEST_TRACE_EXPORT_DIR")) {
    if (*configured) {
      const std::filesystem::path destination(configured);
      ASSERT_TRUE(destination.is_absolute());
      std::error_code error;
      std::filesystem::create_directories(destination, error);
      ASSERT_FALSE(error) << error.message();
      for (const auto& entry : std::filesystem::directory_iterator(directory.path)) {
        const auto filename = entry.path().filename();
        if (!entry.is_regular_file() || filename.string().rfind("hardware", 0) != 0 ||
            entry.path().extension() != ".bin") continue;
        std::filesystem::copy_file(entry.path(), destination / filename,
                                   std::filesystem::copy_options::none, error);
        ASSERT_FALSE(error) << error.message();
      }
    }
  }
  const auto find = [&](std::uint64_t stamp) -> const diagnostics::HardwareCycleRecord* {
    for (const auto& record : records) if (record.manager_time_ns == stamp) return &record;
    ADD_FAILURE() << "missing read stamp " << stamp;
    return nullptr;
  };
  const auto* initial = find(0);
  ASSERT_NE(initial, nullptr);
  EXPECT_EQ(initial->source_write_sequence, 0u);
  EXPECT_FALSE(initial->flags & kHardwareTraceSourceWriteAttempted);
  const auto* normal = find(kNormalReadTime);
  ASSERT_NE(normal, nullptr);
  EXPECT_EQ(normal->source_write_time_ns, kWriteTime);
  EXPECT_GT(normal->source_write_sequence, 0u);
  EXPECT_TRUE(normal->flags & kHardwareTraceSourceWriteSucceeded);
  EXPECT_TRUE(normal->flags & kHardwareTraceCommandFresh);
  ASSERT_EQ(normal->sdk.round_count, 1u);
  EXPECT_LE(normal->source_write_steady_ns, normal->read_start_ns);
  EXPECT_LE(normal->read_start_ns, normal->sdk.rounds[0].start_ns);
  EXPECT_LE(normal->sdk.rounds[0].end_ns, normal->read_end_ns);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    EXPECT_EQ(normal->sdk.rounds[0].motors[i].tx, expected_packets[i]);
    EXPECT_EQ(normal->sdk.rounds[0].motors[i].flags, 1023u);
    EXPECT_EQ(normal->staged_mode[i], 1.);
    EXPECT_EQ(normal->sdk_mode[i], 1.);
    EXPECT_EQ(normal->staged_command.kp[i], 10.);
    EXPECT_EQ(normal->staged_command.position[i], normal->sdk_command.position[i]);
  }
  const auto* expired = find(kExpiredReadTime);
  ASSERT_NE(expired, nullptr);
  EXPECT_EQ(expired->source_write_sequence, normal->source_write_sequence);
  EXPECT_EQ(expired->source_write_time_ns, kWriteTime);
  EXPECT_TRUE(expired->flags & kHardwareTraceWatchdogCleared);
  EXPECT_FALSE(expired->flags & kHardwareTraceCommandFresh);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    EXPECT_EQ(expired->staged_mode[i], 1.);
    EXPECT_EQ(expired->sdk_mode[i], 0.);
    EXPECT_EQ(expired->sdk_command.kp[i], 0.);
  }
  const auto* failed = find(kInactiveReadTime);
  ASSERT_NE(failed, nullptr);
  EXPECT_EQ(failed->source_write_time_ns, kFailedWriteTime);
  EXPECT_GT(failed->source_write_sequence, normal->source_write_sequence);
  EXPECT_TRUE(failed->flags & kHardwareTraceWriteDiscreteInvalid);
  EXPECT_FALSE(failed->flags & kHardwareTraceSourceWriteSucceeded);
  EXPECT_FALSE(failed->flags & kHardwareTraceCommandWrittenAtReadEntry);
  EXPECT_EQ(failed->sdk.round_count, 0u);
}

void CheckActivationConfirmation(bool require_confirmation, bool verified,
                                 hardware_interface::CallbackReturn expected,
                                 bool explicit_requirement = true) {
  MotorPtys motors;
  auto info = PtyHardwareInfo(motors.ports);
  info.hardware_parameters["physical_estop_verified"] = verified ? "true" : "false";
  if (explicit_requirement) {
    info.hardware_parameters["require_physical_estop_confirmation"] =
        require_confirmation ? "true" : "false";
  }
  UnitreeSystemInterface hardware;
  rclcpp_lifecycle::State lifecycle;
  ASSERT_EQ(hardware.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_configure(lifecycle), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(lifecycle), expected);
  const auto states = hardware.export_state_interfaces();
  for (const auto& state : states) {
    if (state.get_name() == "custom_dog/motion_enabled" ||
        state.get_name() == "custom_dog/calibrated") {
      EXPECT_DOUBLE_EQ(state.get_value(), 0.0);
    }
  }
  if (expected == hardware_interface::CallbackReturn::SUCCESS) {
    ASSERT_EQ(hardware.read(rclcpp::Time(0), rclcpp::Duration(0, 4000000)),
              hardware_interface::return_type::OK);
    for (const auto& packet : motors.packets()) {
      EXPECT_EQ(packet[0], 0xfe);
      EXPECT_EQ(packet[1], 0xee);
      EXPECT_EQ((packet[2] >> 4) & 0x07, 0);
      EXPECT_TRUE(std::all_of(packet.begin() + 3, packet.begin() + 15,
                             [](auto byte) { return byte == 0; }));
    }
  } else {
    // Rejected activation never starts the SDK workers or sends a motor frame.
    for (const auto& packet : motors.packets()) {
      EXPECT_TRUE(std::all_of(packet.begin(), packet.end(),
                             [](auto byte) { return byte == 0; }));
    }
  }
  EXPECT_EQ(hardware.on_deactivate(lifecycle), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_TRUE(motors.valid());
}

TEST(UnitreeActivationConfirmation, DefaultRequirementRejectsUnverifiedActivation) {
  CheckActivationConfirmation(true, false, hardware_interface::CallbackReturn::ERROR, false);
}

TEST(UnitreeActivationConfirmation, RequiredVerifiedActivationRemainsDisabled) {
  CheckActivationConfirmation(true, true, hardware_interface::CallbackReturn::SUCCESS);
}

TEST(UnitreeActivationConfirmation, DesktopCanStartWithoutClaimingPhysicalStopVerified) {
  CheckActivationConfirmation(false, false, hardware_interface::CallbackReturn::SUCCESS);
}

class UnitreeMotionGate : public ::testing::Test {
 protected:
  virtual bool StartupAlignmentEnabled() const { return false; }
  virtual bool ParallelLegIoEnabled() const { return false; }
  virtual bool SignedBudgetEnabled() const { return false; }
  void SetUp() override {
    auto info = PtyHardwareInfo(motors_.ports);
    if (StartupAlignmentEnabled()) info.hardware_parameters["startup_alignment_enabled"] = "true";
    if (ParallelLegIoEnabled()) info.hardware_parameters["parallel_leg_io"] = "true";
    if (SignedBudgetEnabled()) info.hardware_parameters["motor_pd_signed_budget"] = "true";
    info.hardware_parameters["physical_estop_verified"] = "true";
    ASSERT_EQ(hardware_.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
    commands_ = hardware_.export_command_interfaces();
    states_ = hardware_.export_state_interfaces();
    for (const auto& command : commands_) names_.push_back(command.get_name());
    ASSERT_EQ(hardware_.on_configure(lifecycle_), hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(hardware_.on_activate(lifecycle_), hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  }
  void TearDown() override {
    hardware_.on_deactivate(lifecycle_);
    EXPECT_TRUE(motors_.valid());
  }
  void Set(const std::string& name, double value) {
    for (auto& interface : commands_) {
      if (interface.get_name() == name) {
        interface.set_value(value);
        return;
      }
    }
    FAIL() << "missing command " << name;
  }
  double State(const std::string& name) {
    for (const auto& interface : states_) {
      if (interface.get_name() == name) return interface.get_value();
    }
    ADD_FAILURE() << "missing state " << name;
    return -1.0;
  }
  hardware_interface::return_type Read() { return hardware_.read(time_, period_); }
  hardware_interface::return_type Write() { return hardware_.write(time_, period_); }
  void CalibrateAndClaim() {
    ASSERT_EQ(hardware_.perform_command_mode_switch(names_, {}), hardware_interface::return_type::OK);
    Set("custom_dog/calibrate", 1.0);
    // Calibration deliberately waits for one complete valid feedback cycle.
    // PTY responder threads share an ordinary scheduler with physics/tests, so
    // a missed 2 ms receive deadline may need the same next-frame retry as the
    // real driver. This only prepares the fixture; fault injections below are
    // each asserted once, and production receive timeouts stay unchanged.
    for (int attempt = 0; attempt < 10 && State("custom_dog/calibrated") < 0.5; ++attempt) {
      ASSERT_EQ(Write(), hardware_interface::return_type::OK);
      ASSERT_EQ(Read(), hardware_interface::return_type::OK);
      ExpectDisabled();
      if (State("custom_dog/calibrated") < 0.5) std::this_thread::sleep_for(1ms);
    }
    ASSERT_DOUBLE_EQ(State("custom_dog/calibrated"), 1.0);
    Set("custom_dog/calibrate", 0.0);
  }
  void EnableTorque() {
    for (const auto& name : kJointNames) {
      Set(std::string(name) + "/effort", 1000.0);
      Set(std::string(name) + "/kd", 0.0);
    }
    Set("custom_dog/motion_enabled", 1.0);
    ASSERT_EQ(Write(), hardware_interface::return_type::OK);
    ASSERT_EQ(Read(), hardware_interface::return_type::OK);
    ASSERT_DOUBLE_EQ(State("custom_dog/motion_enabled"), 1.0);
    ASSERT_DOUBLE_EQ(State("custom_dog/communication_ok"), 1.0);
    for (const auto& name : kJointNames) {
      ASSERT_DOUBLE_EQ(State(std::string(name) + "/valid"), 1.0);
    }
  }
  void ExpectDisabled() {
    EXPECT_DOUBLE_EQ(State("custom_dog/motion_enabled"), 0.0);
    for (const auto& packet : motors_.packets()) {
      EXPECT_EQ((packet[2] >> 4) & 0x07, 0);
      EXPECT_TRUE(std::all_of(packet.begin() + 3, packet.begin() + 15,
                             [](auto byte) { return byte == 0; }));
    }
  }
  MotorPtys motors_;
  UnitreeSystemInterface hardware_;
  std::vector<hardware_interface::CommandInterface> commands_;
  std::vector<hardware_interface::StateInterface> states_;
  std::vector<std::string> names_;
  rclcpp_lifecycle::State lifecycle_;
  rclcpp::Time time_{0};
  rclcpp::Duration period_{0, 4000000};
};

class ParallelRecovery : public UnitreeMotionGate {
 protected:
  bool ParallelLegIoEnabled() const override { return true; }
  double failures_before_injection_ = 0;
  void Prime() {
    if (State("custom_dog/calibrated") < 0.5) CalibrateAndClaim();
    // Ordinary CFS may delay a PTY peer during setup. Establish a clean
    // disabled baseline before arming. Never repeat the injection itself.
    Set("custom_dog/motion_enabled", 0.);
    unsigned clean = 0;
    for (unsigned i = 0; i < 4 * motor_io::kCleanRounds && clean < motor_io::kCleanRounds; ++i) {
      ASSERT_EQ(Write(), hardware_interface::return_type::OK);
      ASSERT_EQ(Read(), hardware_interface::return_type::OK);
      clean = State("custom_dog/communication_ok") > 0.5 ? clean + 1 : 0;
    }
    ASSERT_EQ(clean, motor_io::kCleanRounds);
    EnableTorque();
    failures_before_injection_ = State("custom_dog/io_timeout_count");
    motors_.ClearHistory();
  }
  int Requests(int motor) const {
    int count = 0;
    for (const auto& item : motors_.history()) if (item.index == motor) ++count;
    return count;
  }
};

TEST(RecoveryWindow, FourQueuedCalvesAtObservedHostWakeup) {
  using namespace motor_io;
  // Offsets from the start of the 17:45:06 round in microseconds.
  constexpr int start_us[] = {431, 398, 468, 418};
  constexpr int wait_us[] = {2916, 2946, 2875, 2926};
  std::array<Status, 12> events{};
  std::array<bool, 4> ready{};
  EXPECT_FALSE(RecoveryInBudget(3'394'000, kRoundNs, events, ready));
  for (int leg = 0; leg < 4; ++leg) {
    Attempt first;
    first.result = Result::Late;
    first.poll_result = 1;
    first.queued = 16;
    first.start_ns = start_us[leg] * 1000;
    first.wake_ns = first.start_ns + wait_us[leg] * 1000;
    EXPECT_GT(first.wake_ns, first.start_ns + kResponseNs + kExtraNs);
    EXPECT_GT(first.wake_ns, kRoundNs);
    EXPECT_LT(first.wake_ns, QueuedDeadline(first, kRoundNs));
    ASSERT_TRUE(IsQueuedTail(first, 2));
    ready[leg] = true;
    events[leg * 3 + 2] = {Event::LateRecovered, leg * 3 + 2, 0};
  }
  EXPECT_TRUE(RecoveryInBudget(3'394'000, kRoundNs, events, ready));
  EXPECT_TRUE(RecoveryInBudget(kQueuedRoundNs, kRoundNs, events, ready));
  EXPECT_FALSE(RecoveryInBudget(kQueuedRoundNs + 1, kRoundNs, events, ready));
  ready[1] = false;
  EXPECT_FALSE(RecoveryInBudget(3'394'000, kRoundNs, events, ready));
  ready[1] = true;
  events[0] = {Event::LateRecovered, 0, 0};
  EXPECT_FALSE(RecoveryInBudget(3'394'000, kRoundNs, events, ready));
  events[0] = {};
  events[5].event = Event::RetryRecovered;
  EXPECT_FALSE(RecoveryInBudget(3'394'000, kRoundNs, events, ready));
  events[5].event = Event::DeviceError;
  EXPECT_FALSE(RecoveryInBudget(3'394'000, kRoundNs, events, ready));
}

TEST(RecoveryWindow, QueuedHipsReserveTimeForBothRemainingMotors) {
  using namespace motor_io;
  EXPECT_EQ(PrefixDeadline(kRoundNs, 2), 3'400'000);
  EXPECT_EQ(PrefixDeadline(kRoundNs, 1), 3'700'000);
  std::array<Status, 12> events{};
  std::array<bool, 4> prefix{}, tail{};
  for (int leg = 0; leg < 4; ++leg) {
    events[3 * leg] = {Event::LateRecovered, 3 * leg, 0};
    prefix[leg] = true;
  }
  EXPECT_TRUE(RecoveryInBudget(4'000'000, kRoundNs, events, tail, prefix));
  EXPECT_FALSE(RecoveryInBudget(4'000'001, kRoundNs, events, tail, prefix));
  events[0].event = Event::RetryRecovered;
  EXPECT_FALSE(RecoveryInBudget(3'500'000, kRoundNs, events, tail, prefix));
  int fds[2];
  ASSERT_EQ(::pipe2(fds, O_NONBLOCK | O_CLOEXEC), 0);
  std::uint8_t tx[17]{}, rx[16]{};
  const auto start = NowNs();
  EXPECT_EQ(Transfer(fds[1], tx, rx, start, start + kResponseNs, start).result, Result::Budget);
  EXPECT_EQ(Queued(fds[0]), 0);
  ::close(fds[0]);
  ::close(fds[1]);
}

TEST(RecoveryWindow, OneLateWakeCanCrossOneTickButCannotExtendARetry) {
  using namespace motor_io;
  std::array<Status, 12> events{};
  std::array<bool, 4> ready{};
  Attempt a;
  a.start_ns = 460'000;
  a.wake_ns = 5'600'000;
  a.result = Result::Late;
  a.poll_result = 1;
  a.queued = 16;
  ASSERT_TRUE(IsQueuedTail(a, 2));
  EXPECT_LT(a.wake_ns, QueuedDeadline(a, kRoundNs));
  EXPECT_EQ(QueuedDeadline(a, kRoundNs), 5'960'000);
  events[2] = {Event::LateRecovered, 2, 0};
  ready[0] = true;
  EXPECT_TRUE(RecoveryInBudget(5'800'000, kRoundNs, events, ready));
  EXPECT_FALSE(RecoveryInBudget(6'000'001, kRoundNs, events, ready));
  events[5] = {Event::RetryRecovered, 5, 0};
  EXPECT_FALSE(RecoveryInBudget(5'800'000, kRoundNs, events, ready));
}

TEST(RecoveryWindow, OnlyUntouchedReadableFinalRepliesQualify) {
  using namespace motor_io;
  Attempt a;
  a.result = Result::Late;
  a.queued = 16;
  EXPECT_FALSE(IsQueuedTail(a, 2));
  a.poll_result = 1;
  EXPECT_FALSE(IsQueuedTail(a, 0));
  EXPECT_FALSE(IsQueuedTail(a, 1));
  EXPECT_TRUE(IsQueuedTail(a, 2));
  EXPECT_EQ(QueuedDeadline(a, kRoundNs), kQueuedPacketNs);
  a.start_ns = 500'000;
  EXPECT_EQ(QueuedDeadline(a, kRoundNs), kQueuedRoundNs);
  for (auto count : {0, 15, 17, 255}) {
    a.queued = count;
    EXPECT_FALSE(IsQueuedTail(a, 2));
  }
  a.queued = 16;
  a.bytes = 1;
  EXPECT_FALSE(IsQueuedTail(a, 2));
  a.bytes = 0;
  a.result = Result::Timeout;
  EXPECT_FALSE(IsQueuedTail(a, 2));
}

TEST(RecoveryWindow, ReadyFrameRequiresExactSizeTimeAndValidation) {
  using namespace motor_io;
  int fds[2];
  ASSERT_EQ(::pipe2(fds, O_NONBLOCK | O_CLOEXEC), 0);
  std::array<std::uint8_t, 16> input{}, rx{};
  input[15] = 123;
  const auto read_ready = [&] { return ReadReadyFrame(fds[0], rx.data(), NowNs() + 100'000'000); };
  EXPECT_EQ(read_ready().result, Result::Partial);
  EXPECT_EQ(::write(fds[1], input.data(), 15), 15);
  EXPECT_EQ(read_ready().result, Result::Partial);
  EXPECT_EQ(Queued(fds[0]), 15);
  EXPECT_EQ(::write(fds[1], &input[15], 1), 1);
  EXPECT_EQ(ReadReadyFrame(fds[0], rx.data(), NowNs() - 1).result, Result::Budget);
  EXPECT_EQ(Queued(fds[0]), 16);
  Exchange ex;
  ex.drained = true;
  ex.second = read_ready();
  EXPECT_EQ(ex.second.result, Result::Complete);
  EXPECT_EQ(rx, input);
  EXPECT_EQ(Queued(fds[0]), 0);
  EXPECT_EQ(Classify(ex, true, 0), Event::LateRecovered);
  EXPECT_EQ(Classify(ex, false, 0), Event::InvalidFrame);
  EXPECT_EQ(Classify(ex, true, 5), Event::DeviceError);
  EXPECT_EQ(::write(fds[1], input.data(), 16), 16);
  EXPECT_EQ(::write(fds[1], input.data(), 1), 1);
  EXPECT_EQ(read_ready().result, Result::Excess);
  EXPECT_EQ(Queued(fds[0]), 17);
  ::close(fds[0]);
  ::close(fds[1]);
}

TEST(RecoveryWindow, FourLateRepliesAreIndependentOfOneGlobalRetry) {
  using namespace motor_io;
  std::atomic<bool> claimed{false};
  Attempt late;
  late.result = Result::Late;
  late.queued = 16;
  for (int i = 0; i < 4; ++i)
    EXPECT_EQ(RecoveryAction(late, 16, 100'000, claimed), Action::ReadQueued);
  EXPECT_FALSE(claimed.load());
  EXPECT_EQ(RecoveryAction(late, 16, 0, claimed), Action::Fail);
  EXPECT_EQ(RecoveryAction(late, 17, 100'000, claimed), Action::Fail);
  late.bytes = 16;
  EXPECT_EQ(RecoveryAction(late, 0, 1, claimed), Action::AcceptRead);
  Attempt empty;
  empty.queued = 0;
  EXPECT_EQ(RecoveryAction(empty, 0, 299'999, claimed), Action::Fail);
  EXPECT_EQ(RecoveryAction(empty, 1, 400'000, claimed), Action::Fail);
  EXPECT_EQ(RecoveryAction(empty, -1, 400'000, claimed), Action::Fail);
  EXPECT_EQ(RecoveryAction(empty, 0, 400'000, claimed), Action::Resend);
  EXPECT_EQ(RecoveryAction(empty, 0, 400'000, claimed), Action::Fail);
  EXPECT_EQ(RecoveryAction(empty, 16, 400'000, claimed), Action::ReadQueued);
}

TEST_F(ParallelRecovery, ReplacementWithDeviceErrorStillDisablesMotion) {
  ASSERT_NO_FATAL_FAILURE(Prime());
  motors_.DropOnce(6);
  motors_.MotorErrorReplyFor(6);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_EQ(Requests(6), 2);
  EXPECT_EQ(State("custom_dog/io_last_event"), static_cast<int>(motor_io::Event::DeviceError));
  EXPECT_EQ(State("custom_dog/io_event_joint"), 6.);
  EXPECT_GT(State("custom_dog/io_motor_error"), 0.);
  EXPECT_EQ(State("custom_dog/io_recovered_rounds"), 0.);
  EXPECT_EQ(State("custom_dog/motion_enabled"), 0.);
}

TEST_F(ParallelRecovery, SingleLostHipReplyRequiresARealValidatedReplacement) {
  ASSERT_NO_FATAL_FAILURE(Prime());
  motors_.DropOnce(6);
  EnableTorque();
  EXPECT_EQ(Requests(6), 2);
  const auto history = motors_.history();
  ASSERT_EQ(history.size(), 13u);
  std::vector<MotorPtys::Packet> sent;
  for (const auto& item : history) if (item.index == 6) sent.push_back(item.packet);
  ASSERT_EQ(sent.size(), 2u);
  EXPECT_EQ(sent[0], sent[1]);
  EXPECT_EQ(State("custom_dog/io_timeout_count"), failures_before_injection_);
  EXPECT_EQ(State("custom_dog/io_recovered_rounds"), 1.);
  EXPECT_EQ(State("custom_dog/io_last_event"), static_cast<int>(motor_io::Event::RetryRecovered));
  // No retries on adjacent difficult rounds, even on another UART.
  motors_.DropOnce(9);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_EQ(Requests(9), 2);
  EXPECT_EQ(State("custom_dog/communication_ok"), 0.);
  EXPECT_EQ(State("custom_dog/motion_enabled"), 0.);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
}

TEST_F(ParallelRecovery, RecoveryRearmsAfterCleanRounds) {
  ASSERT_NO_FATAL_FAILURE(Prime());
  motors_.DropOnce(9);
  EnableTorque();
  for (unsigned i = 0; i < motor_io::kCleanRounds; ++i) EnableTorque();
  motors_.DropOnce(9);
  EnableTorque();
  EXPECT_EQ(State("custom_dog/io_recovered_rounds"), 2.);
  EXPECT_EQ(Requests(9), 4 + static_cast<int>(motor_io::kCleanRounds));
}

TEST_F(ParallelRecovery, PersistentSilenceCannotKeepTorqueEnabled) {
  ASSERT_NO_FATAL_FAILURE(Prime());
  motors_.DropReplyFor(9);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_EQ(Requests(9), 2);
  EXPECT_EQ(State("custom_dog/communication_ok"), 0.);
  EXPECT_EQ(State("RL_hip_joint/valid"), 0.);
  const auto packets = motors_.packets();
  EXPECT_EQ(packets[10][2] >> 4, 0);
  EXPECT_EQ(packets[11][2] >> 4, 0);
  EXPECT_EQ(State("custom_dog/io_last_event"), static_cast<int>(motor_io::Event::RetryFailed));
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
  EXPECT_EQ(Read(), hardware_interface::return_type::ERROR);
  ExpectDisabled();
}

TEST_F(ParallelRecovery, NeverRetryPartialCorruptIdentityOrMotorFault) {
  for (int fault = 0; fault < 5; ++fault) {
    SCOPED_TRACE(fault);
    ASSERT_NO_FATAL_FAILURE(Prime());
    if (fault == 0) motors_.ShortReplyFor(6);
    if (fault == 1) motors_.MotorErrorReplyFor(6);
    if (fault == 2) motors_.WrongModeReplyFor(6);
    if (fault == 3) motors_.WrongIdReplyFor(6);
    if (fault == 4) motors_.CorruptReplyFor(6);
    ASSERT_EQ(Write(), hardware_interface::return_type::OK);
    ASSERT_EQ(Read(), hardware_interface::return_type::OK);
    EXPECT_EQ(Requests(6), 1);
    EXPECT_EQ(State("custom_dog/communication_ok"), 0.);
    EXPECT_EQ(State("RR_hip_joint/valid"), 0.);
    motors_.ShortReplyFor(-1);
    motors_.MotorErrorReplyFor(-1);
    motors_.WrongModeReplyFor(-1);
    motors_.WrongIdReplyFor(-1);
    motors_.CorruptReplyFor(-1);
    ASSERT_EQ(Read(), hardware_interface::return_type::OK);
    ExpectDisabled();
  }
}

TEST_F(UnitreeMotionGate, UncalibratedAndCalibratingRemainDisabled) {
  ASSERT_EQ(hardware_.perform_command_mode_switch(names_, {}), hardware_interface::return_type::OK);
  Set("custom_dog/motion_enabled", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
  Set("custom_dog/calibrate", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(State("custom_dog/calibrated"), 1.0);
  ExpectDisabled();
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, PassiveWithNonzeroFeedbackVelocityNeverEnablesDrive) {
  CalibrateAndClaim();
  EXPECT_NE(State("FR_hip_joint/velocity"), 0.0);
  for (const auto& name : kJointNames) Set(std::string(name) + "/kd", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, PureFeedforwardIsBoundedAndZeroSwitchStops) {
  CalibrateAndClaim();
  EnableTorque();
  const DriveParameters parameters;
  const auto packets = motors_.packets();
  for (std::size_t i = 0; i < packets.size(); ++i) {
    const auto& packet = packets[i];
    EXPECT_EQ((packet[2] >> 4) & 0x07, 1);
    EXPECT_TRUE(std::all_of(packet.begin() + 5, packet.begin() + 15,
                           [](auto byte) { return byte == 0; }));
    const auto raw = static_cast<std::int16_t>(packet[3] | (packet[4] << 8));
    const double rotor_torque = raw / 256.0;
    const double gear = i % 3 == 2 ? parameters.calf_total_gear_ratio : parameters.base_gear_ratio;
    const double joint_torque = rotor_torque * gear * parameters.motor_directions[i];
    EXPECT_GT(joint_torque, 23.7 - gear / 256.0);
    EXPECT_LE(joint_torque, 23.7);
  }
  Set("custom_dog/motion_enabled", 0.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, FiveMotorPdFieldsPreserveLegacyGearDirectionAndCalibration) {
  CalibrateAndClaim();
  const DriveParameters parameters;
  std::array<float, kJointCount> target_positions{}, target_velocities{};
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const std::string name(kJointNames[i]);
    const auto joint = i % kJointsPerLeg;
    ASSERT_NEAR(State(name + "/position"), parameters.calibration_pose[joint], 2e-7);
    target_positions[i] = static_cast<float>(parameters.calibration_pose[joint] + 0.04);
    target_velocities[i] = i % 2 == 0 ? 0.125F : -0.125F;
    Set(name + "/position", target_positions[i]);
    Set(name + "/velocity", target_velocities[i]);
    Set(name + "/effort", 1.25);
    Set(name + "/kp", 24.0);
    Set(name + "/kd", 0.75);
  }
  Set("custom_dog/motion_enabled", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(State("custom_dog/communication_ok"), 1.0);
  const auto packets = motors_.packets();
  for (std::size_t i = 0; i < kJointCount; ++i) {
    SCOPED_TRACE(std::string(kJointNames[i]));
    const auto joint = i % kJointsPerLeg;
    const float gear = static_cast<float>(joint == 2
        ? parameters.calf_total_gear_ratio : parameters.base_gear_ratio);
    const float direction = static_cast<float>(parameters.motor_directions[i]);
    const float calibration_pose = static_cast<float>(parameters.calibration_pose[joint]);
    // PTYs report raw rotor position zero. The START zero offset therefore
    // maps the known prone pose back to zero, as in the legacy IOSDK contract.
    MotorCmd expected;
    expected.motorType = MotorType::GO_M8010_6;
    expected.mode = 1;
    expected.id = joint;
    expected.q = static_cast<float>(
        (static_cast<double>(target_positions[i]) - calibration_pose) * gear * direction);
    expected.dq = target_velocities[i] * gear * direction;
    expected.tau = (1.25F / gear) * direction;
    expected.kp = 24.0F / (gear * gear);
    expected.kd = 0.75F / (gear * gear);
    expected.hex_len = 17;
    std::memset(expected.get_motor_send_data(), 0, 17);
    expected.modify_data(&expected);
    MotorPtys::Packet expected_packet{};
    std::copy_n(expected.get_motor_send_data(), expected_packet.size(), expected_packet.begin());
    EXPECT_EQ(packets[i], expected_packet);
    EXPECT_EQ((packets[i][2] >> 4) & 0x07, 1);
    EXPECT_NE(packets[i][3] | (packets[i][4] << 8), 0);  // FF torque
    EXPECT_NE(packets[i][5] | (packets[i][6] << 8), 0);  // velocity
    EXPECT_TRUE(std::any_of(packets[i].begin() + 7, packets[i].begin() + 11,
                            [](auto byte) { return byte != 0; }));  // position
    EXPECT_NE(packets[i][11] | (packets[i][12] << 8), 0);  // Kp
    EXPECT_NE(packets[i][13] | (packets[i][14] << 8), 0);  // Kd
    EXPECT_EQ(Crc(packets[i].data(), 15), packets[i][15] | (packets[i][16] << 8));
  }
}

class UnitreeSignedMotorBudget : public UnitreeMotionGate {
 protected:
  bool SignedBudgetEnabled() const override { return true; }

  std::array<ActuatorCommand, kJointCount> SetPdFrame(
      double ff, double kp, double kd, double position_error, double velocity_error) {
    std::array<ActuatorCommand, kJointCount> targets{};
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const std::string name(kJointNames[i]);
      auto& target = targets[i];
      target.mode = static_cast<std::uint32_t>(ActuatorControlMode::COMPOUND);
      target.position = static_cast<float>(State(name + "/position") + position_error);
      target.velocity = static_cast<float>(State(name + "/velocity") + velocity_error);
      target.effort = static_cast<float>(ff);
      target.kp = static_cast<float>(kp);
      target.kd = static_cast<float>(kd);
      Set(name + "/position", target.position);
      Set(name + "/velocity", target.velocity);
      Set(name + "/effort", ff);
      Set(name + "/kp", kp);
      Set(name + "/kd", kd);
    }
    Set("custom_dog/motion_enabled", 1.0);
    return targets;
  }

  double InstantEffort(const ActuatorCommand& target, std::size_t i) {
    const std::string name(kJointNames[i]);
    return target.effort + target.kp * (target.position - State(name + "/position")) +
        target.kd * (target.velocity - State(name + "/velocity"));
  }

  static float TowardZero(double value) {
    const float nearest = static_cast<float>(value);
    return std::abs(static_cast<double>(nearest)) > std::abs(value)
        ? std::nextafter(nearest, 0.0F) : nearest;
  }

  void ExpectWireFrame(const std::array<ActuatorCommand, kJointCount>& frame) {
    const DriveParameters parameters;
    const auto packets = motors_.packets();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      SCOPED_TRACE(std::string(kJointNames[i]));
      const auto joint = i % kJointsPerLeg;
      const float gear = static_cast<float>(joint == 2
          ? parameters.calf_total_gear_ratio : parameters.base_gear_ratio);
      const float direction = static_cast<float>(parameters.motor_directions[i]);
      const float calibration_pose = static_cast<float>(parameters.calibration_pose[joint]);
      MotorCmd expected;
      expected.motorType = MotorType::GO_M8010_6;
      expected.mode = 1;
      expected.id = joint;
      expected.q = frame[i].kp == 0.0F ? 0.0F : static_cast<float>(
          (static_cast<double>(frame[i].position) - calibration_pose) * gear * direction);
      expected.dq = frame[i].kd == 0.0F ? 0.0F : frame[i].velocity * gear * direction;
      expected.tau = (frame[i].effort / gear) * direction;
      expected.kp = frame[i].kp / (gear * gear);
      expected.kd = frame[i].kd / (gear * gear);
      expected.hex_len = 17;
      std::memset(expected.get_motor_send_data(), 0, 17);
      expected.modify_data(&expected);
      MotorPtys::Packet expected_packet{};
      std::copy_n(expected.get_motor_send_data(), expected_packet.size(), expected_packet.begin());
      EXPECT_EQ(packets[i], expected_packet);
      EXPECT_EQ((packets[i][2] >> 4) & 0x07, 1);
      EXPECT_EQ(Crc(packets[i].data(), 15), packets[i][15] | (packets[i][16] << 8));
    }
  }
};

TEST_F(UnitreeSignedMotorBudget, SignedCancellationPreservesTheMotorPdPacketInsteadOfLegacyL1Scaling) {
  CalibrateAndClaim();
  const auto targets = SetPdFrame(20.0, 50.0, 0.0, -0.2, 0.0);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    ASSERT_NEAR(InstantEffort(targets[i], i), 10.0, 1e-5);
  }
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(State("custom_dog/motion_enabled"), 1.0);
  ASSERT_DOUBLE_EQ(State("custom_dog/communication_ok"), 1.0);
  // Exact SDK bytes retain FF=20 and Kp=50. Legacy L1 would reduce both by
  // roughly 23.7/30, despite the signed instantaneous total being only 10.
  ExpectWireFrame(targets);
}

TEST_F(UnitreeSignedMotorBudget, SignedCancellationRetainsTheIndependentFeedforwardFieldCap) {
  CalibrateAndClaim();
  auto expected = SetPdFrame(40.0, 100.0, 0.0, -0.2, 0.0);
  const double scale = (23.7 * (1.0 - 1e-5)) / 40.0;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    ASSERT_NEAR(InstantEffort(expected[i], i), 20.0, 2e-5);
    expected[i].effort = TowardZero(40.0 * scale);
    expected[i].kp = TowardZero(100.0 * scale);
    ASSERT_LE(std::abs(expected[i].effort), 23.7);
    ASSERT_LE(std::abs(InstantEffort(expected[i], i)), 23.7);
  }
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(State("custom_dog/motion_enabled"), 1.0);
  ExpectWireFrame(expected);
  // The wire's FF field remains within L even though FF+PD alone was feasible.
  const DriveParameters parameters;
  const auto packets = motors_.packets();
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const auto raw = static_cast<std::int16_t>(packets[i][3] | (packets[i][4] << 8));
    const double gear = i % 3 == 2 ? parameters.calf_total_gear_ratio : parameters.base_gear_ratio;
    EXPECT_LE(std::abs(raw / 256.0 * gear), 23.7);
    EXPECT_GT(std::abs(raw / 256.0 * gear), 23.7 - gear / 256.0);
  }
}

TEST_F(UnitreeSignedMotorBudget, EncodedInstantaneousTotalScalesFeedforwardAndBothGainsTogether) {
  CalibrateAndClaim();
  auto expected = SetPdFrame(20.0, 50.0, 1.0, 0.2, 0.5);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const double unbounded_total = InstantEffort(expected[i], i);
    ASSERT_NEAR(unbounded_total, 30.5, 1e-5);
    const double scale = (23.7 * (1.0 - 1e-5)) / unbounded_total;
    expected[i].effort = TowardZero(20.0 * scale);
    expected[i].kp = TowardZero(50.0 * scale);
    expected[i].kd = TowardZero(scale);
    ASSERT_LE(std::abs(expected[i].effort), 23.7);
    ASSERT_LE(std::abs(InstantEffort(expected[i], i)), 23.7);
    ASSERT_GT(std::abs(InstantEffort(expected[i], i)), 23.69);
  }
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(State("custom_dog/motion_enabled"), 1.0);
  // Compare the actual PTY packet with SDK encoding of the final bounded float
  // frame. This verifies the host's encoded frame, not continuous drive torque
  // after gear/protocol quantization or subsequent feedback changes.
  ExpectWireFrame(expected);
}

TEST_F(UnitreeMotionGate, BadFeedbackCrcDisablesTheNextWholeMotorPdFrame) {
  CalibrateAndClaim();
  EnableTorque();
  motors_.CorruptReplyFor(11);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(State("custom_dog/communication_ok"), 0.0);
  EXPECT_DOUBLE_EQ(State("RL_calf_joint/valid"), 0.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  motors_.CorruptReplyFor(-1);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, InvalidLastJointCommandStopsAllMotorsWithoutSendingFoc) {
  CalibrateAndClaim();
  EnableTorque();
  Set("RL_calf_joint/position", std::numeric_limits<double>::quiet_NaN());
  ASSERT_EQ(Write(), hardware_interface::return_type::ERROR);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, ExplicitEnableDoesNotInferAuthorizationFromZeroTorque) {
  CalibrateAndClaim();
  for (const auto& name : kJointNames) {
    Set(std::string(name) + "/kp", 0.0);
    Set(std::string(name) + "/kd", 0.0);
    Set(std::string(name) + "/effort", 0.0);
  }
  Set("custom_dog/motion_enabled", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(State("custom_dog/motion_enabled"), 1.0);
  EXPECT_DOUBLE_EQ(State("custom_dog/communication_ok"), 1.0);
  for (const auto& packet : motors_.packets()) {
    EXPECT_EQ((packet[2] >> 4) & 0x07, 1);
    EXPECT_TRUE(std::all_of(packet.begin() + 3, packet.begin() + 15,
                           [](auto byte) { return byte == 0; }));
  }
}

TEST_F(UnitreeMotionGate, ReleasingAnyCommandDiscardsLatchedTorqueAndRequiresNewEnable) {
  CalibrateAndClaim();
  EnableTorque();
  ASSERT_EQ(hardware_.perform_command_mode_switch({}, {"FR_hip_joint/effort"}),
            hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
  Set("custom_dog/motion_enabled", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
  ASSERT_EQ(hardware_.perform_command_mode_switch({"FR_hip_joint/effort"}, {}),
            hardware_interface::return_type::OK);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, EmergencyStopDisablesDriveInsteadOfApplyingDamping) {
  CalibrateAndClaim();
  EnableTorque();
  Set("custom_dog/emergency_stop", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, InvalidMotionValueStopsAndRejectsWrite) {
  CalibrateAndClaim();
  EnableTorque();
  Set("custom_dog/motion_enabled", 0.5);
  ASSERT_EQ(Write(), hardware_interface::return_type::ERROR);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, NanMotionValueStopsAndRejectsWrite) {
  CalibrateAndClaim();
  EnableTorque();
  Set("custom_dog/motion_enabled", std::numeric_limits<double>::quiet_NaN());
  ASSERT_EQ(Write(), hardware_interface::return_type::ERROR);
  ExpectDisabled();
}

TEST_F(UnitreeMotionGate, DeactivateClearsMotionAndSendsStop) {
  CalibrateAndClaim();
  EnableTorque();
  ASSERT_EQ(hardware_.on_deactivate(lifecycle_), hardware_interface::CallbackReturn::SUCCESS);
  ExpectDisabled();
  ASSERT_EQ(hardware_.on_activate(lifecycle_), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
}

// The profile's absolute deadlines are checked independently of scheduler timing.
TEST(StartupAlignmentDeadlines, LateCycleSkipsForceAndFailedReleaseCannotFinish) {
  StartupAlignment alignment(true);
  alignment.BeginCycle(1.0, false, false);
  EXPECT_EQ(alignment.stage(), StartupAlignment::Stage::WAITING);
  alignment.BeginCycle(1.0, true, true);
  ASSERT_EQ(alignment.stage(), StartupAlignment::Stage::HIP_THIGH);
  alignment.FinishCycle(true);
  alignment.BeginCycle(1.7, true, true);
  ASSERT_EQ(alignment.stage(), StartupAlignment::Stage::RELEASE);
  for (const auto& motor : alignment.command().motors) {
    EXPECT_EQ(motor.mode, 0u);
    EXPECT_FLOAT_EQ(motor.effort, 0.0F);
  }
  alignment.FinishCycle(true);
  alignment.BeginCycle(2.0, true, true);
  alignment.FinishCycle(false);
  EXPECT_EQ(alignment.stage(), StartupAlignment::Stage::ABORTED);
  EXPECT_FALSE(alignment.canCalibrate());
  alignment.BeginCycle(3.0, true, true);
  EXPECT_EQ(alignment.stage(), StartupAlignment::Stage::ABORTED);
}

class UnitreeStartupAlignment : public UnitreeMotionGate {
 protected:
  bool StartupAlignmentEnabled() const override { return true; }
  void BeginAlignment() {
    ASSERT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 1.0);
    ASSERT_EQ(hardware_.perform_command_mode_switch(names_, {}), hardware_interface::return_type::OK);
    ASSERT_EQ(Write(), hardware_interface::return_type::OK);
    ASSERT_EQ(Read(), hardware_interface::return_type::OK);
    ASSERT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 2.0);
    ASSERT_DOUBLE_EQ(State("custom_dog/calibrated"), 0.0);
    ASSERT_DOUBLE_EQ(State("custom_dog/motion_enabled"), 0.0);
  }
  void ExpectAlignmentProfile(bool calf_enabled) {
    const DriveParameters drive;
    // Joint-side magnitudes with rotor signs, in FR, FL, RR, RL order.
    const std::array<std::array<float, 3>, 4> rotor_sign_effort = {{{0.95F, 0.63F, 1.52F},
        {-0.95F, -0.63F, -1.52F}, {-0.95F, 0.63F, 1.52F}, {0.95F, -0.63F, -1.52F}}};
    const auto packets = motors_.packets();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto joint = i % kJointsPerLeg;
      const float gear = static_cast<float>(joint == 2 ? drive.calf_total_gear_ratio : drive.base_gear_ratio);
      MotorCmd expected;
      expected.motorType = MotorType::GO_M8010_6;
      expected.mode = 1;
      expected.id = joint;
      expected.q = expected.dq = expected.kp = expected.kd = 0.0F;
      expected.tau = (joint == 2 && !calf_enabled) ? 0.0F : rotor_sign_effort[i / 3][joint] / gear;
      expected.hex_len = 17;
      std::memset(expected.get_motor_send_data(), 0, 17);
      expected.modify_data(&expected);
      MotorPtys::Packet bytes;
      std::copy_n(expected.get_motor_send_data(), bytes.size(), bytes.begin());
      EXPECT_EQ(packets[i], bytes) << "alignment rotor command differs for " << kJointNames[i];
    }
  }
};

TEST_F(UnitreeStartupAlignment, ExternalUncalibratedCommandsCannotBypassTheFixedProfile) {
  for (const auto& name : kJointNames) {
    Set(std::string(name) + "/position", 2.0);
    Set(std::string(name) + "/effort", 1000.0);
    Set(std::string(name) + "/kp", 100.0);
    Set(std::string(name) + "/kd", 2.0);
  }
  Set("custom_dog/motion_enabled", 1.0);
  Set("custom_dog/calibrate", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
  EXPECT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 1.0);
  EXPECT_DOUBLE_EQ(State("custom_dog/calibrated"), 0.0);
  ASSERT_EQ(hardware_.perform_command_mode_switch(names_, {}), hardware_interface::return_type::OK);
  Set("custom_dog/motion_enabled", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ExpectDisabled();
  EXPECT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 1.0);
  Set("custom_dog/motion_enabled", 0.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 2.0);
  ExpectAlignmentProfile(false);
  EXPECT_DOUBLE_EQ(State("custom_dog/calibrated"), 0.0);
}

TEST_F(UnitreeStartupAlignment, CalvesExtendOnlyInSecondPhaseAndCalibrationWaitsForRelease) {
  BeginAlignment();
  ExpectAlignmentProfile(false);
  Set("custom_dog/calibrate", 1.0);  // Held early request must not be applied on the finishing cycle.
  bool saw_all = false, saw_release = false;
  const auto deadline = std::chrono::steady_clock::now() + 1500ms;
  while (State("custom_dog/startup_alignment") != 5.0 &&
         std::chrono::steady_clock::now() < deadline) {
    ASSERT_EQ(Write(), hardware_interface::return_type::OK);
    ASSERT_EQ(Read(), hardware_interface::return_type::OK);
    const auto stage = State("custom_dog/startup_alignment");
    ASSERT_NE(stage, 6.0);
    if (stage == 2.0) ExpectAlignmentProfile(false);
    if (stage == 3.0) { saw_all = true; ExpectAlignmentProfile(true); }
    if (stage == 4.0) { saw_release = true; ExpectDisabled(); }
    EXPECT_DOUBLE_EQ(State("custom_dog/calibrated"), 0.0);
    EXPECT_DOUBLE_EQ(State("custom_dog/motion_enabled"), 0.0);
    std::this_thread::sleep_for(2ms);
  }
  ASSERT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 5.0);
  EXPECT_TRUE(saw_all);
  EXPECT_TRUE(saw_release);
  ExpectDisabled();
  Set("custom_dog/calibrate", 0.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(State("custom_dog/calibrated"), 0.0);
  CalibrateAndClaim();
  EXPECT_DOUBLE_EQ(State("custom_dog/calibrated"), 1.0);
}

enum class AlignmentAbortCause { CRC, MISSING, ESTOP, STALE_WRITE, RELEASE_CLAIM, DEACTIVATE, RESET };
class UnitreeStartupAbort : public UnitreeStartupAlignment,
                           public ::testing::WithParamInterface<AlignmentAbortCause> {};

TEST_P(UnitreeStartupAbort, AbortStopsEveryLegAndCannotRetryOrCalibrate) {
  BeginAlignment();
  ExpectAlignmentProfile(false);
  motors_.ClearHistory();
  switch (GetParam()) {
    case AlignmentAbortCause::CRC: motors_.CorruptReplyFor(0); break;
    case AlignmentAbortCause::MISSING: motors_.DropReplyFor(0); break;
    case AlignmentAbortCause::ESTOP:
      Set("custom_dog/emergency_stop", 1.0);
      ASSERT_EQ(Write(), hardware_interface::return_type::OK);
      break;
    case AlignmentAbortCause::STALE_WRITE: std::this_thread::sleep_for(120ms); break;
    case AlignmentAbortCause::RELEASE_CLAIM:
      ASSERT_EQ(hardware_.perform_command_mode_switch({}, {"FR_hip_joint/effort"}),
                hardware_interface::return_type::OK);
      break;
    case AlignmentAbortCause::DEACTIVATE:
      ASSERT_EQ(hardware_.on_deactivate(lifecycle_), hardware_interface::CallbackReturn::SUCCESS);
      EXPECT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 6.0);
      ExpectDisabled();
      ASSERT_EQ(hardware_.on_activate(lifecycle_), hardware_interface::CallbackReturn::SUCCESS);
      break;
    case AlignmentAbortCause::RESET:
      Set("custom_dog/calibrate", -1.0);
      ASSERT_EQ(Write(), hardware_interface::return_type::OK);
      break;
  }
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 6.0);
  EXPECT_DOUBLE_EQ(State("custom_dog/calibrated"), 0.0);
  ExpectDisabled();
  if (GetParam() == AlignmentAbortCause::CRC || GetParam() == AlignmentAbortCause::MISSING) {
    const auto history = motors_.history();
    ASSERT_GT(history.size(), 1u);
    EXPECT_EQ(history.front().index, 0u);
    EXPECT_EQ((history.front().packet[2] >> 4) & 0x07, 1);
    // The serial fixture is deliberately sequential: after the first failed
    // exchange every subsequent packet in this same round must already stop.
    for (std::size_t i = 1; i < history.size(); ++i) {
      EXPECT_EQ((history[i].packet[2] >> 4) & 0x07, 0);
      EXPECT_TRUE(std::all_of(history[i].packet.begin() + 3, history[i].packet.begin() + 15,
                             [](auto byte) { return byte == 0; }));
    }
  }
  motors_.CorruptReplyFor(-1);
  motors_.DropReplyFor(-1);
  Set("custom_dog/emergency_stop", 0.0);
  Set("custom_dog/motion_enabled", 0.0);
  Set("custom_dog/calibrate", 0.0);
  ASSERT_EQ(hardware_.perform_command_mode_switch(names_, {}), hardware_interface::return_type::OK);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 6.0);
  ExpectDisabled();
  Set("custom_dog/calibrate", 1.0);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(State("custom_dog/calibrated"), 0.0);
  ExpectDisabled();
}

INSTANTIATE_TEST_SUITE_P(RequiredStops, UnitreeStartupAbort, ::testing::Values(
    AlignmentAbortCause::CRC, AlignmentAbortCause::MISSING, AlignmentAbortCause::ESTOP,
    AlignmentAbortCause::STALE_WRITE, AlignmentAbortCause::RELEASE_CLAIM,
    AlignmentAbortCause::DEACTIVATE, AlignmentAbortCause::RESET));

class UnitreeParallelStartupAlignment : public UnitreeStartupAlignment {
 protected:
  bool ParallelLegIoEnabled() const override { return true; }
};

TEST_F(UnitreeParallelStartupAlignment, AnyWorkerCrcFailureCancelsAndStopsAllFourLegs) {
  BeginAlignment();
  ExpectAlignmentProfile(false);
  motors_.CorruptReplyFor(0);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 6.0);
  EXPECT_DOUBLE_EQ(State("custom_dog/communication_ok"), 0.0);
  ExpectDisabled();
  motors_.CorruptReplyFor(-1);
  ASSERT_EQ(Write(), hardware_interface::return_type::OK);
  ASSERT_EQ(Read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(State("custom_dog/startup_alignment"), 6.0);
  ExpectDisabled();
}

}  // namespace
}  // namespace custom_dog_control
