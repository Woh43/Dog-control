#include <gtest/gtest.h>

#include <future>
#include <limits>

#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/control/CalibrationGate.hpp"
#include "custom_dog_control/control/JoystickMapping.hpp"
#include "custom_dog_control/control/RealtimeScheduling.hpp"
#include "custom_dog_control/control/ReverseMotionGuard.hpp"
#include "custom_dog_control/control/MotionAttitudeGuard.hpp"
#include "custom_dog_control/control/MotionHeightGuard.hpp"
#include "custom_dog_control/control/TimingStatistics.hpp"
#include "custom_dog_control/control/TrotHeightReference.hpp"
#include "custom_dog_control/hardware/ActuatorTypes.hpp"
#include "custom_dog_control/hardware/Calibration.hpp"

namespace custom_dog_control {
namespace {

TEST(ControlContract, InvalidImuAxisCannotPoisonEstimator) {
  ImuSample imu;
  EXPECT_TRUE(FiniteImuSample(imu));
  for (std::size_t axis = 0; axis < 3; ++axis) {
    auto invalid = imu;
    invalid.angular_velocity[axis] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(FiniteImuSample(invalid));
    invalid = imu;
    invalid.linear_acceleration[axis] = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(FiniteImuSample(invalid));
  }
  for (std::size_t axis = 0; axis < 4; ++axis) {
    auto invalid = imu;
    invalid.orientation_wxyz[axis] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(FiniteImuSample(invalid));
  }
  imu.orientation_wxyz.fill(0.0);
  EXPECT_FALSE(FiniteImuSample(imu));
}

TEST(ControlContract, CalibrationEpochRejectsRawPoseAndResetsExactlyOnEdges) {
  CalibrationGate gate;
  EXPECT_FALSE(gate.Update(false));
  EXPECT_FALSE(gate.ready());
  EXPECT_TRUE(gate.Update(true));
  EXPECT_TRUE(gate.ready());
  EXPECT_FALSE(gate.Update(true));
  EXPECT_TRUE(gate.Update(false));  // Fault or zero reset.
  EXPECT_FALSE(gate.ready());
  EXPECT_FALSE(gate.Update(false));
  EXPECT_TRUE(gate.Update(true));  // Recalibration creates a fresh epoch.
  gate.Reset();
  EXPECT_FALSE(gate.ready());
  EXPECT_TRUE(gate.Update(true));  // Reactivation also reinitializes.
}

TEST(ControlContract, StartupAssistRequiresReleaseThenFreshStartAfterCompletion) {
  StartupCalibrationInputGate gate;
  EXPECT_FALSE(gate.Allow(false, false));  // Startup waiting.
  EXPECT_FALSE(gate.Allow(false, true));   // START during applied torque.
  EXPECT_FALSE(gate.Allow(true, true));    // Still held when release completes.
  EXPECT_FALSE(gate.Allow(true, true));    // Never replay a queued calibration.
  EXPECT_FALSE(gate.Allow(true, false));   // Release START after completion.
  EXPECT_TRUE(gate.Allow(true, true));     // Fresh START is admitted.
  EXPECT_FALSE(gate.Allow(false, true));  // Aborted assist cannot calibrate.
  gate.Reset();
  EXPECT_TRUE(gate.Allow(true, true));     // Assist disabled keeps old flow.
}

TEST(ControlContract, HeldStartIsNotReleasedByLtPriorityOrMissingInput) {
  StartupCalibrationInputGate gate;
  VelocityLimits limits;
  std::array<float, 6> axes{};
  std::array<int, 8> buttons{};
  buttons[7] = 1;
  EXPECT_FALSE(gate.Allow(false, true));  // START during assist.
  axes[2] = 1.0;
  buttons[0] = 1;
  auto input = MapJoystickInput(axes, buttons, limits, true, false, 1.0);
  ASSERT_EQ(input.requested_mode, JoystickModeRequest::STANCE);
  ASSERT_TRUE(input.calibration_button_valid);
  EXPECT_TRUE(input.calibration_pressed);
  EXPECT_FALSE(gate.Allow(true, input.calibration_pressed));
  EXPECT_FALSE(gate.Allow(true, false, false));  // Missing input is not release.
  buttons[0] = 0;
  input = MapJoystickInput(axes, buttons, limits, true, false, 2.0);
  ASSERT_EQ(input.requested_mode, JoystickModeRequest::CALIBRATE);
  EXPECT_FALSE(gate.Allow(true, input.calibration_pressed));
  buttons[7] = 0;
  input = MapJoystickInput(axes, buttons, limits, true, false, 3.0);
  EXPECT_FALSE(gate.Allow(true, input.calibration_pressed));
  EXPECT_FALSE(gate.Allow(true, false, false));  // Do not undo observed release.
  buttons[7] = 1;
  input = MapJoystickInput(axes, buttons, limits, true, false, 4.0);
  EXPECT_TRUE(gate.Allow(true, input.calibration_pressed));
}

TEST(ControlContract, JointAndFootOrderIsFixed) {
  EXPECT_EQ(kJointNames.front(), "FR_hip_joint");
  EXPECT_EQ(kJointNames[3], "FL_hip_joint");
  EXPECT_EQ(kJointNames[6], "RR_hip_joint");
  EXPECT_EQ(kJointNames[9], "RL_hip_joint");
  EXPECT_EQ(kFootFrameNames[0], "FR_foot");
  EXPECT_EQ(kFootFrameNames[3], "RL_foot");
}

TEST(ControlContract, DefaultStandingTrotHas350msSupportAnd250msSwingPerLeg) {
  EXPECT_DOUBLE_EQ(kTrotHalfPeriodSeconds, 0.30);
  EXPECT_EQ(TrotModeAtTime(0.00), kTrotFrRlMode);
  EXPECT_EQ(TrotModeAtTime(0.249), kTrotFrRlMode);
  EXPECT_EQ(TrotModeAtTime(0.250), kStanceMode);
  EXPECT_EQ(TrotModeAtTime(0.300), kTrotFlRrMode);
  EXPECT_EQ(TrotModeAtTime(0.549), kTrotFlRrMode);
  EXPECT_EQ(TrotModeAtTime(0.550), kStanceMode);
  EXPECT_EQ(TrotModeAtTime(0.600), kTrotFrRlMode);
  const auto schedule = MakeTrotContactSchedule(
      kTrotPeriodSeconds, kTrotDoubleSupportSeconds, kTrotFrRlMode);
  ASSERT_EQ(schedule.modes, (std::vector<std::size_t>{9, 15, 6, 15}));
  ASSERT_EQ(schedule.times.size(), 5U);
  const std::array<double, 5> times{0., .25, .30, .55, .60};
  for (std::size_t i = 0; i < times.size(); ++i) {
    EXPECT_NEAR(schedule.times[i], times[i], 1e-12);
  }
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    double support = 0., swing = 0.;
    for (std::size_t i = 0; i < schedule.modes.size(); ++i) {
      const auto dt = schedule.times[i + 1] - schedule.times[i];
      if (ContactFlags(schedule.modes[i])[leg]) support += dt;
      else swing += dt;
    }
    EXPECT_NEAR(support, .35, 1e-12);
    EXPECT_NEAR(swing, .25, 1e-12);
  }

  EXPECT_EQ(ContactFlags(kTrotFrRlMode),
            (std::array<bool, 4>{true, false, false, true}));
  EXPECT_EQ(ContactFlags(kTrotFlRrMode),
            (std::array<bool, 4>{false, true, true, false}));
}

TEST(ControlContract, ConfiguredTrotPeriodPreservesDiagonalOrderAndWraparound) {
  EXPECT_EQ(TrotModeAtTime(0.199, 0.4), kTrotFrRlMode);
  EXPECT_EQ(TrotModeAtTime(0.200, 0.4), kTrotFlRrMode);
  EXPECT_EQ(TrotModeAtTime(0.399, 0.4), kTrotFlRrMode);
  EXPECT_EQ(TrotModeAtTime(0.400, 0.4), kTrotFrRlMode);
  EXPECT_EQ(TrotModeAtTime(-0.001, 0.4), kTrotFlRrMode);
  EXPECT_THROW(TrotModeAtTime(0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(TrotModeAtTime(0.0, -0.5), std::invalid_argument);
  EXPECT_THROW(TrotModeAtTime(0.0, std::numeric_limits<double>::infinity()),
               std::invalid_argument);
}

TEST(ControlContract, TrotOverlapKeepsBothDiagonalOrdersAndFullStanceTransfers) {
  const auto schedule = MakeTrotContactSchedule(0.5, 0.05, kTrotFrRlMode);
  ASSERT_EQ(schedule.times.size(), 5U);
  const std::array<double, 5> expected{0.0, 0.2, 0.25, 0.45, 0.5};
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(schedule.times[i], expected[i], 1e-12);
  }
  EXPECT_EQ(schedule.modes, (std::vector<std::size_t>{9, 15, 6, 15}));
  EXPECT_EQ(MakeTrotContactSchedule(0.5, 0.05, kTrotFlRrMode).modes,
            (std::vector<std::size_t>{6, 15, 9, 15}));
  EXPECT_EQ(MakeTrotContactSchedule(0.25, 0.0, kTrotFrRlMode).times,
            (std::vector<double>{0.0, 0.125, 0.25}));
  EXPECT_THROW(MakeTrotContactSchedule(0.5, 0.25, 9), std::invalid_argument);
  EXPECT_THROW(MakeTrotContactSchedule(0.5, -0.01, 9), std::invalid_argument);
  EXPECT_THROW(MakeTrotContactSchedule(0.5, 0.05, 15), std::invalid_argument);
}

TEST(ControlContract, TrotCommandThresholdsHaveHysteresis) {
  VelocityCommand command;
  EXPECT_FALSE(ExceedsTrotEntryThreshold(command));
  EXPECT_TRUE(IsBelowTrotExitThreshold(command));

  command.vx = 0.015;
  EXPECT_FALSE(ExceedsTrotEntryThreshold(command));
  EXPECT_FALSE(IsBelowTrotExitThreshold(command));

  command.vx = 0.021;
  EXPECT_TRUE(ExceedsTrotEntryThreshold(command));
  EXPECT_FALSE(IsBelowTrotExitThreshold(command));

  command = {};
  command.vy = -0.021;
  EXPECT_TRUE(ExceedsTrotEntryThreshold(command));
  command = {};
  command.yaw = 0.05;
  EXPECT_FALSE(ExceedsTrotEntryThreshold(command));
  EXPECT_FALSE(IsBelowTrotExitThreshold(command));
  command.yaw = 0.051;
  EXPECT_TRUE(ExceedsTrotEntryThreshold(command));
}

TEST(ControlContract, Rep103ConversionOccursOnce) {
  EXPECT_DOUBLE_EQ(LegacyJoyLateralToRep103(0.1, true), -0.1);
  EXPECT_DOUBLE_EQ(LegacyJoyLateralToRep103(0.1, false), 0.1);
}

TEST(ControlContract, LegacyStartRequestsCalibrationWithoutStandOrStickMotion) {
  const std::vector<float> axes(6, 0.0F);
  std::vector<int> buttons(10, 0);
  buttons[7] = 1;
  const auto input = MapJoystickInput(axes, buttons, VelocityLimits{}, true, true, 12.5);
  EXPECT_EQ(input.requested_mode, JoystickModeRequest::CALIBRATE);
  EXPECT_FALSE(input.active);
  EXPECT_DOUBLE_EQ(input.velocity.vx, 0.0);
  EXPECT_DOUBLE_EQ(input.velocity.vy, 0.0);
  EXPECT_DOUBLE_EQ(input.velocity.yaw, 0.0);
  EXPECT_DOUBLE_EQ(input.stamp_seconds, 12.5);
  EXPECT_DOUBLE_EQ(input.velocity.stamp_seconds, 12.5);
}

TEST(ControlContract, LegacyFaceButtonsRequireTheOldLeftTriggerCombination) {
  std::vector<float> axes(6, 0.0F);
  std::vector<int> buttons(10, 0);
  const std::array<JoystickModeRequest, 4> expected{
      JoystickModeRequest::STANCE, JoystickModeRequest::PASSIVE,
      JoystickModeRequest::TROT, JoystickModeRequest::ESTOP};
  for (std::size_t button = 0; button < expected.size(); ++button) {
    SCOPED_TRACE(button);
    buttons.assign(10, 0);
    buttons[button] = 1;
    for (const float released : {-1.0F, 0.0F}) {
      axes[2] = released;
      EXPECT_EQ(MapJoystickInput(axes, buttons, {}, true, true, 0.0).requested_mode,
                JoystickModeRequest::NONE);
    }
    axes[2] = 1.0F;
    const auto input = MapJoystickInput(axes, buttons, {}, true, true, 0.0);
    EXPECT_EQ(input.requested_mode, expected[button]);
    EXPECT_FALSE(input.active);  // A trigger is not a velocity command.
  }
  buttons.assign(10, 0);
  axes[2] = 1.0F;
  EXPECT_EQ(MapJoystickInput(axes, buttons, {}, true, true, 0.0).requested_mode,
            JoystickModeRequest::NONE);
}

TEST(ControlContract, LegacyEmergencyStopPrecedesPoweredReturnAndOtherModes) {
  std::vector<float> axes(6, 0.0F);
  std::vector<int> buttons(10, 0);
  axes[2] = 1.0F;
  buttons[0] = buttons[1] = buttons[2] = buttons[3] = buttons[7] = 1;
  EXPECT_EQ(MapJoystickInput(axes, buttons, {}, true, true, 0.0).requested_mode,
            JoystickModeRequest::ESTOP);
  buttons[3] = 0;
  EXPECT_EQ(MapJoystickInput(axes, buttons, {}, true, true, 0.0).requested_mode,
            JoystickModeRequest::PASSIVE);
  buttons[1] = 0;
  EXPECT_EQ(MapJoystickInput(axes, buttons, {}, true, true, 0.0).requested_mode,
            JoystickModeRequest::STANCE);
  buttons[0] = 0;
  EXPECT_EQ(MapJoystickInput(axes, buttons, {}, true, true, 0.0).requested_mode,
            JoystickModeRequest::TROT);
  buttons[2] = 0;
  EXPECT_EQ(MapJoystickInput(axes, buttons, {}, true, true, 0.0).requested_mode,
            JoystickModeRequest::CALIBRATE);
}

TEST(ControlContract, EventJoyLeftStickTranslatesAndRightStickTurns) {
  const VelocityLimits limits;
  const std::vector<int> buttons(10, 0);
  for (const bool legacy_y_right : {false, true}) {
    for (const float sign : {-1.0F, 1.0F}) {
      for (const std::size_t axis : {0U, 1U, 3U}) {
        SCOPED_TRACE(axis);
        SCOPED_TRACE(sign);
        std::vector<float> axes(6, 0.0F);
        axes[axis] = sign;
        const auto input = MapJoystickInput(
            axes, buttons, limits, true, legacy_y_right, 1.0);
        EXPECT_DOUBLE_EQ(input.velocity.vx, axis == 1 ? -sign * limits.vx : 0.0);
        EXPECT_DOUBLE_EQ(input.velocity.vy, axis == 0 ? -sign * limits.vy : 0.0);
        EXPECT_DOUBLE_EQ(input.velocity.yaw, axis == 3 ? -sign * limits.yaw : 0.0);
        EXPECT_TRUE(input.active);
        EXPECT_EQ(input.requested_mode, JoystickModeRequest::NONE);
      }
    }
  }
}

TEST(ControlContract, EventJoyCombinedTranslationAndTurnUseIndependentScales) {
  VelocityLimits limits;
  limits.vx = 3.0;
  limits.vx_reverse = .10;
  limits.vy = .6;
  limits.yaw = 3.0;
  const std::array<double, 6> axes{-.54, -1., -1., 1., 0., -1.};
  const std::array<int, 10> buttons{};
  const auto input = MapJoystickInput(axes, buttons, limits, true, true, 1., .20);
  EXPECT_DOUBLE_EQ(input.velocity.vx, 3.);
  EXPECT_NEAR(input.velocity.vy, .3, 1e-12);
  EXPECT_DOUBLE_EQ(input.velocity.yaw, -3.);
  EXPECT_EQ(input.requested_mode, JoystickModeRequest::NONE);
}

TEST(ControlContract, LegacyDeadbandContinuousMappingAllowsLowSpeed) {
  const VelocityLimits limits;
  const std::vector<int> buttons(10, 0);
  for (const float sign : {-1.0F, 1.0F}) {
    for (const std::size_t axis : {0U, 1U, 3U}) {
      SCOPED_TRACE(axis);
      SCOPED_TRACE(sign);
      std::vector<float> axes(6, 0.0F);
      axes[axis] = sign * 0.079F;
      auto input = MapJoystickInput(axes, buttons, limits, true, true, 0.0);
      EXPECT_DOUBLE_EQ(input.velocity.vx, 0.0);
      EXPECT_DOUBLE_EQ(input.velocity.vy, 0.0);
      EXPECT_DOUBLE_EQ(input.velocity.yaw, 0.0);
      EXPECT_FALSE(input.active);
      axes[axis] = sign * 0.08F;
      input = MapJoystickInput(axes, buttons, limits, true, true, 0.0);
      EXPECT_FALSE(input.active);
      axes[axis] = sign * 0.126F;
      input = MapJoystickInput(axes, buttons, limits, true, true, 0.0);
      EXPECT_NEAR(input.velocity.vx, axis == 1 ? -sign * 0.05 * limits.vx : 0.0, 1e-8);
      EXPECT_NEAR(input.velocity.vy, axis == 0 ? -sign * 0.05 * limits.vy : 0.0, 1e-8);
      EXPECT_NEAR(input.velocity.yaw, axis == 3 ? -sign * 0.05 * limits.yaw : 0.0, 1e-8);
    }
  }
  std::vector<float> axes(6, 0.0F);
  axes[1] = 1.0F;
  axes[3] = -0.079F;
  axes[0] = 0.079F;
  auto input = MapJoystickInput(axes, buttons, limits, true, true, 0.0);
  EXPECT_DOUBLE_EQ(input.velocity.vx, -limits.vx);
  EXPECT_DOUBLE_EQ(input.velocity.vy, 0.0);
  EXPECT_DOUBLE_EQ(input.velocity.yaw, 0.0);
  auto full_range = limits;
  full_range.vx = 1.0;
  axes[1] = -0.126F;
  input = MapJoystickInput(axes, buttons, full_range, true, true, 0.0);
  EXPECT_NEAR(input.velocity.vx, 0.05, 1e-8);
  EXPECT_TRUE(ExceedsTrotEntryThreshold(input.velocity));
}

TEST(ControlContract, CenteredJoystickRetainsCmdVelPriorityAndBrakesWithoutReplacement) {
  VelocityCommandSelector selector;
  JoystickInput joy;
  joy.velocity.active = joy.active = true;
  joy.velocity.vx = 0.3;
  joy.stamp_seconds = 1.0;
  VelocityCommand cmd_vel;
  cmd_vel.active = true;
  cmd_vel.stamp_seconds = 1.0;
  cmd_vel.vx = 0.1;
  EXPECT_DOUBLE_EQ(selector.Select(joy, cmd_vel, 1.0, 0.3, 0.3).vx, 0.3);
  joy.velocity.vx = 0.0;
  joy.active = false;
  EXPECT_DOUBLE_EQ(selector.Select(joy, {}, 1.1, 0.3, 0.3).vx, 0.0);
  EXPECT_TRUE(selector.last_source_was_joystick());
  EXPECT_DOUBLE_EQ(selector.Select(joy, cmd_vel, 1.1, 0.3, 0.3).vx, 0.1);
  EXPECT_FALSE(selector.last_source_was_joystick());
}

TEST(ControlContract, JoystickBrakingStartsAtSubmittedReferenceAndContinuesBetweenSubmissions) {
  const double first = SlewJoystickAxis(0.4, 0.0, 0.2, 0.2, 0.4, 0.004);
  EXPECT_NEAR(first, 0.1984, 1e-12);
  EXPECT_NEAR(SlewJoystickAxis(first, 0.0, 0.2, 0.2, 0.4, 0.004), 0.1968, 1e-12);
  EXPECT_NEAR(SlewJoystickAxis(0.3, -0.4, 0.0004, 0.2, 0.4, 0.004), -0.0006, 1e-12);
}

TEST(ControlContract, LegacyIncompleteJoyFramesCannotRequestModesOrVelocity) {
  std::vector<float> axes(6, 1.0F);
  std::vector<int> buttons(10, 1);
  const auto check_invalid = [](const auto& input) {
    EXPECT_EQ(input.requested_mode, JoystickModeRequest::NONE);
    EXPECT_FALSE(input.active);
    EXPECT_FALSE(input.velocity.active);
    EXPECT_DOUBLE_EQ(input.velocity.vx, 0.0);
    EXPECT_DOUBLE_EQ(input.velocity.vy, 0.0);
    EXPECT_DOUBLE_EQ(input.velocity.yaw, 0.0);
  };
  axes.resize(5);
  check_invalid(MapJoystickInput(axes, buttons, {}, true, true, 0.0));
  axes.resize(6, 1.0F);
  buttons.resize(7);
  check_invalid(MapJoystickInput(axes, buttons, {}, true, true, 0.0));
  check_invalid(MapJoystickInput(std::vector<float>{}, std::vector<int>{},
                                {}, true, true, 0.0));
}

TEST(ControlContract, ModernJoystickLayoutAndSingleButtonRequestsRemainUnchanged) {
  const VelocityLimits limits;
  std::vector<float> axes{0.5F, -1.0F, -1.0F, -0.5F, 0.0F, 0.0F};
  std::vector<int> buttons(10, 0);
  buttons[0] = 1;
  auto input = MapJoystickInput(axes, buttons, limits, false, true, 0.0);
  EXPECT_DOUBLE_EQ(input.velocity.vx, -limits.vx);
  EXPECT_DOUBLE_EQ(input.velocity.vy, -0.5 * limits.vy);
  EXPECT_DOUBLE_EQ(input.velocity.yaw, -0.5 * limits.yaw);
  EXPECT_EQ(input.requested_mode, JoystickModeRequest::STANCE);
  buttons[0] = 0;
  buttons[2] = 1;
  EXPECT_EQ(MapJoystickInput(axes, buttons, limits, false, true, 0.0).requested_mode,
            JoystickModeRequest::TROT);
  buttons[3] = buttons[1] = 1;
  EXPECT_EQ(MapJoystickInput(axes, buttons, limits, false, true, 0.0).requested_mode,
            JoystickModeRequest::ESTOP);
  axes.assign(6, 0.0F);
  buttons.assign(10, 0);
  axes[0] = 0.05F;
  input = MapJoystickInput(axes, buttons, limits, false, false, 0.0);
  EXPECT_NEAR(input.velocity.vy, 0.05 * limits.vy, 1e-9);
}

TEST(ControlContract, StartCalibrationAlignsDirectlyToUrdfPronePose) {
  EXPECT_NEAR(kProneCalibrationPose[0], 0.0, 1e-12);
  EXPECT_NEAR(kProneCalibrationPose[1], 71.8 * kDegreesToRadians, 1e-12);
  EXPECT_NEAR(kProneCalibrationPose[2], -161.8 * kDegreesToRadians, 1e-12);

  constexpr double kGearRatio = 6.33;
  constexpr double kDirection = -1.0;
  constexpr double kRawMotorPosition = -9.5;
  const double uncalibrated = MotorPositionToUncalibratedUrdf(
      kRawMotorPosition, kGearRatio, kDirection);
  const double offset = CalibrationOffset(uncalibrated, 1);
  EXPECT_NEAR(
      CalibratedUrdfPosition(uncalibrated, offset),
      kProneCalibrationPose[1], 1e-12);
  EXPECT_NEAR(
      UrdfPositionToMotor(
          kProneCalibrationPose[1], offset, kGearRatio, kDirection),
      kRawMotorPosition, 1e-12);
}

TEST(ControlContract, RealHardwareUsesSharedFoldedCalibrationPose) {
  const DriveParameters parameters;
  EXPECT_NEAR(parameters.calibration_pose[0], 0.0, 1e-12);
  EXPECT_NEAR(
      parameters.calibration_pose[1], 71.8 * kDegreesToRadians, 1e-12);
  EXPECT_NEAR(
      parameters.calibration_pose[2], -161.8 * kDegreesToRadians, 1e-12);
}

TEST(ControlContract, VelocityIsClampedAndSlewLimited) {
  VelocityLimits limits;
  VelocityCommand requested;
  requested.vx = 1.0;
  requested.vy = -1.0;
  requested.yaw = 1.0;
  const auto clamped = ClampVelocity(requested, limits);
  EXPECT_DOUBLE_EQ(clamped.vx, 0.30);
  EXPECT_DOUBLE_EQ(clamped.vy, -0.10);
  EXPECT_DOUBLE_EQ(clamped.yaw, 0.30);

  const auto first = SlewVelocity({}, clamped, limits, 0.1);
  EXPECT_NEAR(first.vx, 0.06, 1e-12);
  EXPECT_NEAR(first.vy, -0.06, 1e-12);
  EXPECT_NEAR(first.yaw, 0.08, 1e-12);
}

TEST(ControlContract, SolverKeepsInheritedCpuMaskAndYieldsToRealtimeIo) {
  auto check = std::async(std::launch::async, [] {
    cpu_set_t before, after;
    ASSERT_EQ(sched_getaffinity(0, sizeof(before), &before), 0);
    scheduling::ConfigureSolverThread("test-sqp");
    ASSERT_EQ(sched_getaffinity(0, sizeof(after), &after), 0);
    EXPECT_TRUE(CPU_EQUAL(&before, &after));
    EXPECT_EQ(sched_getscheduler(0), SCHED_OTHER);
  });
  check.get();
}

TEST(ControlContract, SmallOverrunsDoNotAccumulateInTheSolverPeriod) {
  using namespace std::chrono_literals;
  using scheduling::BoundedSolverDeadline;
  const std::chrono::steady_clock::time_point t{};
  // A 22 ms solve starts the next one immediately. Its 16 ms successor
  // finishes at 38 ms and waits for the original 40 ms release.
  const auto first = BoundedSolverDeadline(t + 20ms, t, t + 22ms, 20ms);
  EXPECT_EQ(first, t + 20ms);
  EXPECT_EQ(BoundedSolverDeadline(first + 20ms, t + 22ms, t + 38ms, 20ms), t + 40ms);
}

TEST(ControlContract, SolverBoundsPhaseRecoveryAndDropsMissedPeriods) {
  using namespace std::chrono_literals;
  using scheduling::BoundedSolverDeadline;
  const std::chrono::steady_clock::time_point t{};
  const auto late = BoundedSolverDeadline(t + 20ms, t, t + 28ms, 20ms);
  EXPECT_EQ(late, t + 24ms);
  EXPECT_EQ(BoundedSolverDeadline(late + 20ms, t + 28ms, t + 34ms, 20ms), t + 44ms);
  EXPECT_EQ(BoundedSolverDeadline(t + 20ms, t + 9ms, t + 15ms, 20ms), t + 25ms);
  EXPECT_EQ(BoundedSolverDeadline(t + 20ms, t, t + 65ms, 20ms), t + 65ms);
  EXPECT_EQ(BoundedSolverDeadline(t + 10ms, t, t + 14ms, 10ms), t + 12ms);
  EXPECT_EQ(BoundedSolverDeadline(t + 50ms, t, t + 59ms, 50ms), t + 55ms);
}

TEST(ControlContract, ForwardStickKeepsLinearRangeAndRequestsStepsBelowThreshold) {
  VelocityLimits limits;
  limits.vx = 3.0;
  limits.vx_reverse = .10;
  std::array<double, 6> axes{};
  const std::array<int, 8> buttons{};
  for (const bool legacy : {false, true}) {
    const auto forward = [&](double value) {
      axes[1] = legacy ? -value : value;
      return MapJoystickInput(axes, buttons, limits, legacy, false, 0., .20);
    };
    EXPECT_FALSE(forward(.08).active);
    EXPECT_DOUBLE_EQ(forward(.08).velocity.vx, 0.);
    EXPECT_TRUE(forward(.080001).step_in_place);
    EXPECT_DOUBLE_EQ(forward(.080001).velocity.vx, 0.);
    axes[3] = .03;
    EXPECT_TRUE(forward(.10).step_in_place);
    axes[3] = 0.;
    EXPECT_NEAR(forward(.54).velocity.vx, 1.50, 1e-12);
    EXPECT_DOUBLE_EQ(forward(1.).velocity.vx, 3.);
    EXPECT_DOUBLE_EQ(forward(1.1).velocity.vx, 3.);
    EXPECT_DOUBLE_EQ(forward(-1.).velocity.vx, -.10);
  }
  VelocityCommand cmd_vel;
  cmd_vel.vx = .025;
  EXPECT_DOUBLE_EQ(ClampVelocity(cmd_vel, limits).vx, .025);
}

TEST(ControlContract, SlowStickStepsOnlyWhileFreshAndSelected) {
  VelocityLimits limits;
  limits.vx = limits.vx_reverse.emplace(1.);
  limits.vy = .8;
  limits.yaw = 3.1415;
  const std::array<int, 10> buttons{};
  for (bool legacy : {false, true}) {
    const auto sample = [&](float x, float y, float yaw = 0.f) {
      const float sign = legacy ? -1.f : 1.f;
      const std::array<float, 6> axes{sign*y, sign*x, -1.f, sign*yaw, 0.f, -1.f};
      return MapJoystickInput(axes, buttons, limits, legacy, false, 1., .20, .20, .20);
    };
    EXPECT_FALSE(sample(.08f, -.08f).active);
    for (float sign : {-1.f, 1.f}) {
      const auto small = sample(sign*.263f, sign*.309f);
      ASSERT_TRUE(small.active);
      EXPECT_TRUE(small.step_in_place);
      EXPECT_DOUBLE_EQ(small.velocity.vx, 0.);
      EXPECT_DOUBLE_EQ(small.velocity.vy, 0.);
      const auto boundary = sample(sign*.264f, sign*.31f);
      EXPECT_FALSE(boundary.step_in_place);
      EXPECT_NEAR(boundary.velocity.vx, sign*.2, 1e-7);
      EXPECT_NEAR(boundary.velocity.vy, sign*.2, 1e-7);
      const auto mixed = sample(sign*.2f, sign, sign);
      EXPECT_FALSE(mixed.step_in_place);
      EXPECT_DOUBLE_EQ(mixed.velocity.vx, 0.);
      EXPECT_DOUBLE_EQ(mixed.velocity.vy, sign*.8);
      EXPECT_DOUBLE_EQ(mixed.velocity.yaw, sign*3.1415);
      EXPECT_DOUBLE_EQ(sample(sign, 0.f).velocity.vx, sign);
      EXPECT_TRUE(sample(0.f, sign*.15f).step_in_place);
      EXPECT_FALSE(sample(sign*.15f, 0.f, sign).step_in_place);
      VelocityCommand cmd{.05, 0., 0., 1., true};
      VelocityCommandSelector selector;
      EXPECT_DOUBLE_EQ(selector.Select(small, cmd, 1., .3, .3).vx, 0.);
      EXPECT_TRUE(selector.step_in_place());
      EXPECT_FALSE(selector.Select(small, {}, 1.31, .3, .3).active);
      EXPECT_FALSE(selector.step_in_place());
      EXPECT_DOUBLE_EQ(selector.Select(sample(0.f, 0.f), cmd, 1., .3, .3).vx, .05);
      EXPECT_FALSE(selector.step_in_place());
    }
  }
}

TEST(ControlContract, ForwardFloorStartsAfterNeutralAndDoesNotOverrideBrakingOrGuards) {
  const auto step = [](double current, double target, double submitted) {
    return SlewJoystickAxis(current, target, submitted, .20, .40, .004, .12, .30);
  };
  EXPECT_DOUBLE_EQ(step(0., 1., 0.), .30);
  EXPECT_NEAR(step(.30, 1., .30), .3008, 1e-12);
  EXPECT_NEAR(step(.8, 0., .30), .2984, 1e-12);
  EXPECT_NEAR(step(.30, -.10, .30), .2984, 1e-12);
  EXPECT_NEAR(step(-.1, .4, -.1), -.0984, 1e-12);
  EXPECT_DOUBLE_EQ(step(-.001, .4, -.001), 0.);
  EXPECT_DOUBLE_EQ(step(0., .22, 0.), .22);  // combined turn budget
  EXPECT_DOUBLE_EQ(SlewJoystickAxis(0., .5, 0., 0., .4, .004, .12, .30), 0.);
  EXPECT_DOUBLE_EQ(LimitAcceleratingReference(.30, -.05, .20, .30), .30);
  EXPECT_DOUBLE_EQ(LimitAcceleratingReference(1., .05, .20, .30), .30);
  EXPECT_DOUBLE_EQ(LimitAcceleratingReference(1., .4, .20, .30), .60);
  EXPECT_DOUBLE_EQ(LimitAcceleratingReference(.15, .0, .20, .30), .15);
  EXPECT_DOUBLE_EQ(LimitAcceleratingReference(0., .0, .20, .30), 0.);
  EXPECT_DOUBLE_EQ(LimitAcceleratingReference(-.10, .0, .20, .30), -.10);
  EXPECT_DOUBLE_EQ(LimitAcceleratingReference(1., .0, .20), .20);
}

TEST(ControlContract, ReverseSpeedUsesFullStickRangeAndAnIndependentCommandCap) {
  VelocityLimits limits;
  limits.vx = 1.0;
  limits.vx_reverse = 0.10;
  std::array<double, 6> axes{};
  const std::array<int, 8> buttons{};
  axes[1] = 0.54;
  EXPECT_NEAR(MapJoystickInput(axes, buttons, limits, true, true, 0.0).velocity.vx,
              -0.05, 1e-12);
  axes[1] = 1.0;
  EXPECT_DOUBLE_EQ(MapJoystickInput(axes, buttons, limits, true, true, 0.0).velocity.vx, -0.10);
  EXPECT_DOUBLE_EQ(MapJoystickInput(axes, buttons, limits, false, false, 0.0).velocity.vx, 1.0);
  axes[1] = -1.0;
  EXPECT_DOUBLE_EQ(MapJoystickInput(axes, buttons, limits, true, true, 0.0).velocity.vx, 1.0);
  EXPECT_DOUBLE_EQ(MapJoystickInput(axes, buttons, limits, false, false, 0.0).velocity.vx, -0.10);
  VelocityCommand request;
  request.vx = -2.0;
  EXPECT_DOUBLE_EQ(ClampVelocity(request, limits).vx, -0.10);
  request.vx = 2.0;
  EXPECT_DOUBLE_EQ(ClampVelocity(request, limits).vx, 1.0);
}

TEST(ControlContract, ReverseAccelerationIsIndependentOfBrakingAndForwardAcceleration) {
  VelocityLimits limits;
  limits.acceleration_xy = 0.20;
  limits.acceleration_x_reverse = 0.12;
  VelocityCommand current;
  VelocityCommand target;
  target.vx = -0.10;
  EXPECT_NEAR(SlewVelocity(current, target, limits, 0.1).vx, -0.012, 1e-12);
  current.vx = 0.01;
  EXPECT_NEAR(SlewVelocity(current, target, limits, 0.1).vx, -0.006, 1e-12);
  current.vx = -0.08;
  target.vx = 0.0;
  EXPECT_NEAR(SlewVelocity(current, target, limits, 0.1).vx, -0.06, 1e-12);
  target.vx = 1.0;
  EXPECT_NEAR(SlewVelocity({}, target, limits, 0.1).vx, 0.02, 1e-12);

  EXPECT_NEAR(SlewJoystickAxis(0.0, -0.1, 0.0, 0.2, 0.4, 0.1, 0.12), -0.012, 1e-12);
  EXPECT_NEAR(SlewJoystickAxis(0.06, -0.1, 0.02, 0.2, 0.4, 0.1, 0.12), -0.006, 1e-12);
  EXPECT_NEAR(SlewJoystickAxis(-0.1, 0.0, -0.08, 0.2, 0.4, 0.1, 0.12), -0.04, 1e-12);
}

TEST(ControlContract, ReverseGuardLatchesSagUntilTheCapturedStanceHeightRecovers) {
  ReverseMotionGuard guard;
  guard.ObserveStance(0.325, 0.0, true, 0.004, .34);
  for (int i = 0; i < 100; ++i) {
    EXPECT_FALSE(guard.Update(0.313, true, -0.0045, -0.004, 0.50, 0.004));
  }
  for (int i = 0; i < 15; ++i) {
    EXPECT_FALSE(guard.Update(0.314, true, -0.06, -0.04, 0.50, 0.004));
  }
  EXPECT_TRUE(guard.Update(0.314, true, -0.06, -0.04, 0.50, 0.004));
  EXPECT_TRUE(guard.Update(0.320, false, 0.0, 0.0, 0.0, 0.004));
  guard.FinishStop();
  EXPECT_FALSE(guard.braking());
  EXPECT_TRUE(guard.reverseInhibited());
  EXPECT_FALSE(guard.AllowsOtherMotion());
  for (int i = 0; i < 20; ++i) guard.ObserveStance(0.319, 0.0, true, 0.004, .34);
  EXPECT_TRUE(guard.AllowsOtherMotion());
  EXPECT_TRUE(guard.reverseInhibited());
  for (int i = 0; i < 50; ++i) guard.ObserveStance(.321, .3, true, .004, .34, false);
  EXPECT_TRUE(guard.reverseInhibited());
  for (int i = 0; i < 19; ++i) guard.ObserveStance(.321, .3, true, .004, .34, true);
  EXPECT_TRUE(guard.reverseInhibited());
  guard.ObserveStance(.321, .3, true, .004, .34, false);
  for (int i = 0; i < 20; ++i) guard.ObserveStance(.321, .3, true, .004, .34, true);
  EXPECT_FALSE(guard.reverseInhibited());
}

TEST(ControlContract, ReverseGuardRequiresConsecutiveHighTorqueSamples) {
  ReverseMotionGuard guard;
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(guard.Update(0.325, true, -0.1, 0.0, 0.95, 0.004));
  }
  for (int i = 0; i < 16; ++i) {
    EXPECT_FALSE(guard.Update(0.325, true, -0.10, -0.05, 0.20, 0.004));
  }
  EXPECT_FALSE(guard.Update(0.325, true, -0.015, -0.015, 0.95, 0.10));
  EXPECT_FALSE(guard.Update(0.325, true, -0.015, -0.015, 0.89, 0.004));
  for (int i = 0; i < 9; ++i) {
    EXPECT_FALSE(guard.Update(0.325, true, -0.015, -0.015, 0.95, 0.004));
  }
  EXPECT_TRUE(guard.Update(0.325, true, -0.015, -0.015, 0.95, 0.004));
  guard.Reset();
  EXPECT_FALSE(guard.braking());
  EXPECT_FALSE(guard.reverseInhibited());
}

TEST(ControlContract, TurnGuardUsesHeightRollOrRearKneeAndReleasesOnlyWhenAllRecover) {
  for (int signal = 0; signal < 4; ++signal) {
    MotionHeightGuard guard;
    for (int i = 0; i < 6; ++i) {
      guard.ObserveTurn(.9, signal == 0 ? .323 : .34,
                        signal == 1 ? -.075 : signal == 2 ? .075 : 0.,
                        signal == 3 ? .094 : .12, true, .004, .34);
    }
    EXPECT_TRUE(guard.turnLimited());
    EXPECT_LT(guard.LimitTurn(1., 1.5, .004), .9);
    EXPECT_DOUBLE_EQ(guard.LimitTurn(-.12, 1.5, .004), -.12);
    for (int i = 0; i < 60; ++i) guard.ObserveTurn(.3, .34, -.055, .12, true, .004, .34);
    EXPECT_TRUE(guard.turnLimited());
    for (int i = 0; i < 50; ++i) guard.ObserveTurn(.3, .34, .0, .12, true, .004, .34);
    EXPECT_FALSE(guard.turnLimited());
  }
}

TEST(ControlContract, TurnSagNeedsSustainedRiskAndDoesNotMaskNormalStop) {
  MotionHeightGuard guard;
  guard.ObserveStance(.33, true, .004, .34);
  for (int i = 0; i < 20; ++i) guard.ObserveTurn(.5, .31, 0., .075, true, .004, .34);
  EXPECT_FALSE(guard.turnLimited());
  for (int i = 0; i < 5; ++i) guard.ObserveTurn(-.8, .314, 0., .10, true, .05, .34);
  EXPECT_FALSE(guard.turnLimited());
  guard.ObserveTurn(-.8, .314, 0., .10, true, .004, .34);
  EXPECT_TRUE(guard.turnLimited());
  EXPECT_FALSE(guard.active());
  for (int i = 0; i < 10; ++i) {
    EXPECT_NEAR(guard.LimitTurn(-1.2, 1.5, .004), -.8 + .006 * (i + 1), 1e-12);
  }
  EXPECT_DOUBLE_EQ(guard.LimitTurn(0., 1.5, .004), 0.);
  for (int i = 0; i < 70; ++i) {
    guard.ObserveTurn(-.4, .30, 0., .08, true, .004, .34);
    guard.Update(.30, true, .004);
  }
  EXPECT_TRUE(guard.turnLimited());
  EXPECT_TRUE(guard.stopping());
  for (int i = 0; i < 49; ++i) guard.ObserveTurn(-.4, .33, 0., .11, true, .004, .34);
  EXPECT_TRUE(guard.turnLimited());
  guard.ObserveTurn(-.4, .33, 0., .11, true, .004, .34);
  EXPECT_FALSE(guard.turnLimited());
  for (int i = 0; i < 10; ++i) guard.ObserveTurn(.9, .33, 0., .078, true, .004, .34);
  EXPECT_TRUE(guard.turnLimited());
  guard.ObserveTurn(.9, .31, 0., .07, false, .004, .34);
  EXPECT_FALSE(guard.turnLimited());
}

TEST(ControlContract, MotionHeightGuardSlowsFirstAndStopsAfterContinuedSag) {
  MotionHeightGuard guard;
  guard.ObserveStance(0.329, true, 0.004, .34);
  guard.Update(0.303, true, 0.10);
  for (int i = 0; i < 18; ++i) guard.Update(0.303, true, 0.004);
  EXPECT_FALSE(guard.active());
  guard.Update(0.303, true, 0.004);
  EXPECT_TRUE(guard.active());
  EXPECT_FALSE(guard.stopping());
  for (int i = 0; i < 50; ++i) guard.Update(0.303, true, 0.004);
  EXPECT_TRUE(guard.stopping());
  for (int i = 0; i < 100; ++i) guard.ObserveStance(0.32, false, 0.004, .34);
  EXPECT_TRUE(guard.stopping());
  for (int i = 0; i < 100; ++i) guard.ObserveStance(0.316, true, 0.004, .34);
  EXPECT_TRUE(guard.stopping());
  for (int i = 0; i < 50; ++i) guard.ObserveStance(0.321, true, 0.004, .34);
  EXPECT_FALSE(guard.active());
  EXPECT_FALSE(guard.stopping());
}

TEST(ControlContract, MotionHeightGuardAllowsBriefShallowSagAndStopsIfItPersists) {
  MotionHeightGuard guard;
  guard.ObserveStance(0.34, true, 0.004, .34);
  // A 2.4 cm drop lies between the sustained and early trigger depths.
  for (int i = 0; i < 69; ++i) guard.Update(0.316, true, 0.004);
  EXPECT_FALSE(guard.active());
  EXPECT_FALSE(guard.stopping());
  guard.Update(0.316, true, 0.004);
  EXPECT_TRUE(guard.active());
  EXPECT_TRUE(guard.stopping());
}

TEST(ControlContract, AttitudeBrakeUsesDwellAndRequiresQuietSupportAfterSevereTilt) {
  MotionAttitudeGuard guard;
  for (int i = 0; i < 5; ++i) guard.Update(.18, 0., 0., true, false, .004);
  guard.Update(0., 0., 0., true, false, .004);
  EXPECT_FALSE(guard.active());
  for (int i = 0; i < 6; ++i) guard.Update(0., -.08, 1.8, true, false, .004);
  EXPECT_TRUE(guard.active());
  EXPECT_FALSE(guard.stopping());
  for (int i = 0; i < 50; ++i) guard.Update(0., 0., .1, true, false, .004);
  EXPECT_FALSE(guard.active());
  EXPECT_FALSE(guard.allowForwardFloor());
  for (int i = 0; i < 5; ++i) guard.Update(-.26, 0., 0., true, false, .004);
  ASSERT_TRUE(guard.stopping());
  for (int i = 0; i < 60; ++i) guard.Update(0., 0., 0., true, false, .004);
  EXPECT_TRUE(guard.stopping());
  for (int i = 0; i < 49; ++i) guard.Update(0., 0., 0., false, true, .004);
  EXPECT_TRUE(guard.stopping());
  guard.Update(0., 0., 0., false, true, .004);
  EXPECT_TRUE(guard.allowForwardFloor());
  EXPECT_FALSE(guard.active());
}

TEST(ControlContract, Nominal32cmUpdatesHeightTurnAndRearmThresholdsTogether) {
  MotionHeightGuard guard;
  guard.ObserveStance(.353267, true, .004);
  ASSERT_DOUBLE_EQ(*guard.referenceHeight(), .32);
  for (int i = 0; i < 25; ++i) guard.ObserveTurn(.9, .32, .0, .12, true, .004);
  EXPECT_FALSE(guard.turnLimited());
  for (int i = 0; i < 7; ++i) guard.ObserveTurn(.9, .304, .0, .12, true, .004);
  EXPECT_TRUE(guard.turnLimited());
  guard.BeginStoppedRecovery(.295);
  ASSERT_TRUE(guard.stopping());
  for (int i = 0; i < 51; ++i) guard.ObserveStance(.311, true, .004);
  EXPECT_FALSE(guard.stopping());
}

TEST(ControlContract, TallParkingSampleCannotRaiseRearmAboveWbcTarget) {
  MotionHeightGuard guard;
  ReverseMotionGuard reverse;
  for (int i = 0; i < 750; ++i) {
    guard.ObserveStance(.353267, true, .004, .34);
    reverse.ObserveStance(.353267, .4, true, .004, .34);
  }
  ASSERT_DOUBLE_EQ(*guard.referenceHeight(), .34);
  ASSERT_DOUBLE_EQ(*reverse.recoveryThreshold(), .335);
  for (int i = 0; i < 80; ++i) guard.Update(.326, true, .004);
  EXPECT_FALSE(guard.active());
  guard.BeginStoppedRecovery(.315);
  ASSERT_TRUE(guard.stopping());
  for (int i = 0; i < 60; ++i) guard.ObserveStance(.329, true, .004, .34);
  for (int i = 0; i < 60; ++i) guard.ObserveStance(.331, false, .004, .34);
  for (int i = 0; i < 49; ++i) guard.ObserveStance(.331, true, .004, .34);
  EXPECT_TRUE(guard.stopping());
  guard.ObserveStance(.331, true, .004, .34);
  EXPECT_FALSE(guard.stopping());
  guard.Reset();
  guard.ObserveStance(.36, true, .004, .325);
  EXPECT_DOUBLE_EQ(*guard.referenceHeight(), .325);
}

TEST(ControlContract, MotionHeightGuardRequiresRecoveryWhenParkingLow) {
  MotionHeightGuard guard;
  guard.ObserveStance(0.34, true, 0.004, .34);
  guard.BeginStoppedRecovery(0.325);
  EXPECT_FALSE(guard.stopping());
  guard.BeginStoppedRecovery(0.316);
  EXPECT_TRUE(guard.active());
  EXPECT_TRUE(guard.stopping());
  for (int i = 0; i < 50; ++i) guard.ObserveStance(0.332, true, 0.004, .34);
  EXPECT_FALSE(guard.stopping());
}

TEST(ControlContract, MotionHeightGuardRecoversFromBriefSagWithoutStopping) {
  MotionHeightGuard guard;
  guard.ObserveStance(0.34, true, 0.004, .34);
  for (int i = 0; i < 21; ++i) guard.Update(0.314, true, 0.004);
  ASSERT_TRUE(guard.active());
  for (int i = 0; i < 50; ++i) guard.Update(0.335, true, 0.004);
  EXPECT_FALSE(guard.active());
  EXPECT_FALSE(guard.stopping());
}

TEST(ControlContract, TrotHeightPreviewStartsBeforeUnloadingAndFollowsThroughOnTheNewDiagonal) {
  TrotHeightReference reference;
  auto update = [&](double z, double vz, std::optional<double> until_unload) {
    return reference.Update(0.332, 0.34, z, vz, until_unload, true, false, 0.004);
  };
  EXPECT_FALSE(update(0.331, -0.20, std::nullopt));
  EXPECT_FALSE(update(0.331, -0.20, 0.20));
  EXPECT_FALSE(update(0.331, 0.15, 0.050));
  auto preview = update(0.331, -0.20, 0.050);
  ASSERT_TRUE(preview);
  EXPECT_DOUBLE_EQ(preview->position_m, 0.332);
  EXPECT_DOUBLE_EQ(preview->velocity_mps, 0.0);
  EXPECT_NEAR(preview->extra_acceleration_limit_mps2, 0.1, 1e-12);
  for (int i = 0; i < 15; ++i) preview = update(0.309, -0.20, std::nullopt);
  ASSERT_TRUE(preview);
  EXPECT_DOUBLE_EQ(preview->extra_acceleration_limit_mps2, TrotHeightReference::kMaxExtraAcceleration);
  for (int i = 0; i < 12; ++i) preview = update(0.334, 0.02, std::nullopt);
  EXPECT_FALSE(preview);
  EXPECT_FALSE(update(0.314, 0.0, std::nullopt));
}

TEST(ControlContract, TrotHeightPreviewKeepsTheGuardBudgetAndResetsBetweenBouts) {
  TrotHeightReference reference;
  EXPECT_FALSE(reference.Update(0.35, 0.34, 0.32, -0.2, 0.05, true, true, 0.004));
  EXPECT_FALSE(reference.Update(0.35, 0.34, 0.32, -0.2, 0.05, false, false, 0.004));
  auto early = reference.Update(0.35, 0.34, 0.32, -0.2, 0.05, true, false, 0.020);
  ASSERT_TRUE(early);
  EXPECT_DOUBLE_EQ(early->position_m, 0.34);
  EXPECT_NEAR(early->extra_acceleration_limit_mps2, 0.1, 1e-12);
  early = reference.Update(0.35, 0.34, 0.31, -0.2, std::nullopt, false, true, 0.004);
  ASSERT_TRUE(early);
  EXPECT_NEAR(early->extra_acceleration_limit_mps2, 0.2, 1e-12);
  reference.Reset();
  EXPECT_FALSE(reference.Update(0.35, 0.34, 0.31, -0.2, std::nullopt, true, true, 0.004));
  EXPECT_FALSE(reference.Update(std::nullopt, 0.34, 0.31, -0.2, 0.03, true, false, 0.004));
}

TEST(ControlContract, TimingWindowIsBounded) {
  TimingWindow<4> timing;
  timing.Add(1.0);
  timing.Add(2.0);
  timing.Add(3.0);
  timing.Add(4.0);
  timing.Add(5.0);
  const auto snapshot = timing.Snapshot();
  EXPECT_EQ(snapshot.samples, 4U);
  EXPECT_DOUBLE_EQ(snapshot.mean, 3.5);
  EXPECT_DOUBLE_EQ(snapshot.p99, 5.0);
  EXPECT_DOUBLE_EQ(snapshot.maximum, 5.0);
}

}  // namespace
}  // namespace custom_dog_control

TEST(ReverseStick, DirectionalFloorsDoNotOverrideReleaseOrReversal) {
  using namespace custom_dog_control;
  VelocityLimits limits;
  limits.vx = 3.;
  limits.vx_reverse = 1.;
  std::array<double, 6> axes{};
  std::array<int, 10> buttons{};
  for (bool legacy : {false, true}) {
    for (auto [deflection, expected] : {std::pair{0., 0.}, {.08, 0.}, {.080001, 0.},
                                       {.54, -.5}, {1., -1.}, {-.54, 1.5}}) {
      axes[1] = legacy ? deflection : -deflection;
      const auto input = MapJoystickInput(axes, buttons, limits, legacy, false, 0., .2, .2);
      EXPECT_NEAR(input.velocity.vx, expected, 1e-7);
    }
  }
  auto next = [](double from, double target) {
    return SlewJoystickAxis(from, target, from, .4, .65, .004, .24, .2, .2);
  };
  EXPECT_DOUBLE_EQ(next(0., -1.), -.2);
  EXPECT_NEAR(next(-.2, -1.), -.20096, 1e-9);
  EXPECT_NEAR(next(.2, 3.), .2016, 1e-9);
  EXPECT_NEAR(next(-.2, 0.), -.1974, 1e-9);
  EXPECT_DOUBLE_EQ(next(.001, -1.), 0.);
  EXPECT_DOUBLE_EQ(next(-.001, 3.), 0.);
  EXPECT_DOUBLE_EQ(next(0., 0.), 0.);
}

TEST(AttitudeTransfer, RebalancesBeforeTheWalkingBrakeAndKeepsMonitoringTheStop) {
  custom_dog_control::MotionAttitudeGuard guard;
  EXPECT_FALSE(guard.rebalanceTransfer(.03, .02, .5));
  EXPECT_TRUE(guard.rebalanceTransfer(.075, .02, .5));
  EXPECT_TRUE(guard.rebalanceTransfer(0., -.11, .0));
  EXPECT_FALSE(guard.stopping());
  for (int i = 0; i < 6; ++i) guard.Update(.25, 0., 0., true, false, .004);
  EXPECT_TRUE(guard.stopping());
  EXPECT_TRUE(guard.rebalanceTransfer(.01, .01, .1));
}

TEST(GuardRecovery, AttitudeWarningCanRecoverWithoutRestoringAStaleOrReversedRequest) {
  custom_dog_control::MotionAttitudeGuard guard;
  for (int i = 0; i < 6; ++i) guard.Update(.15, 0., .2, true, false, .004);
  ASSERT_TRUE(guard.active());
  EXPECT_DOUBLE_EQ(guard.LimitedAxis(.09, 1.55, .4, 1., .60, .004, true), .09);
  for (int i = 0; i < 20; ++i) guard.Update(.05, 0., .8, true, false, .004);
  ASSERT_TRUE(guard.recovering());
  double speed = .09;
  for (int i = 0; i < 400; ++i) {
    const double next = guard.LimitedAxis(speed, 1.55, .4, 1., .60, .004, true);
    ASSERT_LE(next - speed, .001601);
    speed = next;
  }
  EXPECT_DOUBLE_EQ(speed, .60);
  EXPECT_DOUBLE_EQ(guard.LimitedAxis(.09, 1., .4, 1., .60, .004, false), .09);
  EXPECT_LT(guard.LimitedAxis(.09, -1., .4, 1., .60, .004, true), .09);
  for (int i = 0; i < 5; ++i) guard.Update(.25, 0., .2, true, false, .004);
  EXPECT_FALSE(guard.recovering());
  EXPECT_LT(guard.LimitedAxis(.09, 1., .4, 1., .60, .004, true), .09);
}

TEST(GuardRecovery, ReverseCreepRequiresSustainedSupportAndRetainsTheOriginalBrakeHeight) {
  custom_dog_control::ReverseMotionGuard guard;
  guard.ObserveStance(.320, .3, true, .004, .32);
  for (int i = 0; i < 16; ++i) guard.Update(.302, true, -.2, -.2, .3, .004);
  ASSERT_TRUE(guard.braking());
  guard.FinishStop();
  for (int i = 0; i < 100; ++i) guard.ObserveStance(.312, .3, true, .004, .32, false);
  EXPECT_DOUBLE_EQ(guard.LimitRequest(-1.), 0.);
  for (int i = 0; i < 59; ++i) guard.ObserveStance(.312, .3, true, .004, .32, true);
  EXPECT_TRUE(guard.reverseBlocked());
  guard.ObserveStance(.312, .3, true, .004, .32, true);
  ASSERT_TRUE(guard.restricted());
  EXPECT_DOUBLE_EQ(guard.LimitRequest(-1.), -.20);
  EXPECT_DOUBLE_EQ(guard.LimitRequest(.7), .7);
  EXPECT_DOUBLE_EQ(*guard.recoveryThreshold(), .315);
  auto full = guard;
  for (int i = 0; i < 20; ++i) full.ObserveStance(.316, .3, true, .004, .32, true);
  EXPECT_DOUBLE_EQ(full.LimitRequest(-1.), -1.);
  for (int i = 0; i < 16; ++i) guard.Update(.309, true, -.2, -.2, .3, .004);
  EXPECT_TRUE(guard.braking());
}

TEST(GuardRecovery, TurningCapTracksTheWorstMarginInBothDirections) {
  custom_dog_control::MotionHeightGuard guard;
  auto limit = [&](double z, double knee) {
    double result = 0.;
    for (int i = 0; i < 250; ++i) {
      guard.ObserveTurn(1., z, .06, knee, true, .004, .32);
      result = guard.LimitTurn(-3., 2., .004);
    }
    return -result;
  };
  EXPECT_NEAR(limit(.295, .11), .4, 1e-6);
  EXPECT_NEAR(limit(.305, .11), .8, 1e-6);
  EXPECT_GT(limit(.312, .11), .8);
  EXPECT_NEAR(limit(.312, .08), .4, 1e-6);
}
