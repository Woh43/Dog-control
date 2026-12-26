#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unistd.h>

#include <ocs2_core/PreComputation.h>
#include <ocs2_oc/oc_data/TimeDiscretization.h>

#include <legged_interface/SwingReferenceSettings.h>
#include <legged_interface/SwitchedModelReferenceManager.h>
#include <legged_interface/constraint/NormalVelocityConstraintCppAd.h>
#include <legged_interface/constraint/ZeroVelocityConstraintCppAd.h>

#include "custom_dog_control/control/GaitTransitionTiming.hpp"

namespace ocs2 {
namespace legged_robot {
namespace {

class TemporaryInfo {
 public:
  explicit TemporaryInfo(const std::string& text) {
    char name[] = "/tmp/custom_dog_swing_reference_XXXXXX";
    const int fd = mkstemp(name);
    if (fd < 0) throw std::runtime_error("mkstemp failed");
    close(fd);
    path_ = name;
    std::ofstream(path_) << text;
  }
  ~TemporaryInfo() { std::remove(path_.c_str()); }
  const std::string& path() const { return path_; }
 private:
  std::string path_;
};

// A Cartesian identity plant exercises the actual EndEffectorLinearConstraint evaluator/Jacobians.
class CartesianFootKinematics final : public EndEffectorKinematics<scalar_t> {
 public:
  CartesianFootKinematics* clone() const override { return new CartesianFootKinematics(*this); }
  const std::vector<std::string>& getIds() const override { return ids_; }
  std::vector<vector3_t> getPosition(const vector_t& state) const override { return {state.head<3>()}; }
  std::vector<vector3_t> getVelocity(const vector_t&, const vector_t& input) const override { return {input.head<3>()}; }
  std::vector<vector3_t> getOrientationError(const vector_t&, const std::vector<quaternion_t>&) const override {
    return {vector3_t::Zero()};
  }
  std::vector<VectorFunctionLinearApproximation> getPositionLinearApproximation(const vector_t& state) const override {
    auto result = VectorFunctionLinearApproximation::Zero(3, state.size(), 0);
    result.f = state.head<3>();
    result.dfdx.leftCols<3>().setIdentity();
    return {result};
  }
  std::vector<VectorFunctionLinearApproximation> getVelocityLinearApproximation(const vector_t& state,
                                                                              const vector_t& input) const override {
    auto result = VectorFunctionLinearApproximation::Zero(3, state.size(), input.size());
    result.f = input.head<3>();
    result.dfdu.leftCols<3>().setIdentity();
    return {result};
  }
  std::vector<VectorFunctionLinearApproximation> getOrientationErrorLinearApproximation(
      const vector_t& state, const std::vector<quaternion_t>&) const override {
    return {VectorFunctionLinearApproximation::Zero(3, state.size(), 0)};
  }
 private:
  const std::vector<std::string> ids_{"foot"};
};

ModeSchedule TrotSchedule() { return ModeSchedule({.2, .4, .6, .8}, {15, 9, 6, 9, 15}); }

SwingTrajectoryPlanner::Config SwingConfig() {
  SwingTrajectoryPlanner::Config config;
  config.swingHeight = .10;
  config.swingTimeScale = .15;
  config.liftOffVelocity = .05;
  config.touchDownVelocity = -.10;
  return config;
}

std::shared_ptr<GaitSchedule> MakeGaitSchedule() {
  return std::make_shared<GaitSchedule>(TrotSchedule(), ModeSequenceTemplate({0., .2, .4}, {9, 6}), 0.);
}

class ReferenceManagerProbe final : public SwitchedModelReferenceManager {
 public:
  using SwitchedModelReferenceManager::SwitchedModelReferenceManager;
  using SwitchedModelReferenceManager::modifyReferences;
};

TEST(AbsoluteSwingReference, MissingSectionPreservesConfiguredPlaneZeroAndVelocityOnlyDefaults) {
  TemporaryInfo file("model_settings\n{\n positionErrorGain 13\n}\n");
  const auto settings = loadSwingReferenceSettings(file.path(), "swing_reference", false);
  EXPECT_DOUBLE_EQ(settings.flatGroundFootCenterHeight, 0.);
  EXPECT_DOUBLE_EQ(settings.positionErrorGain, 0.);
}

TEST(AbsoluteSwingReference, SeparateSwingSettingsDoNotReadOrChangeTheStanceGain) {
  TemporaryInfo file("model_settings\n{\n positionErrorGain 0\n}\nswing_reference\n{\n"
                     " flatGroundFootCenterHeight 0.026\n positionErrorGain 20\n}\n");
  const auto settings = loadSwingReferenceSettings(file.path(), "swing_reference", false);
  EXPECT_DOUBLE_EQ(settings.flatGroundFootCenterHeight, .026);
  EXPECT_DOUBLE_EQ(settings.positionErrorGain, 20.);
}

TEST(AbsoluteSwingReference, InvalidConfigurationIsRejectedInsteadOfDisablingRestorationSilently) {
  for (const std::string& value : {"-1", "nan", "inf", "invalid"}) {
    TemporaryInfo file("swing_reference\n{\n positionErrorGain " + value + "\n}\n");
    EXPECT_ANY_THROW(loadSwingReferenceSettings(file.path(), "swing_reference", false));
  }
  TemporaryInfo badHeight("swing_reference\n{\n flatGroundFootCenterHeight nan\n}\n");
  EXPECT_ANY_THROW(loadSwingReferenceSettings(badHeight.path(), "swing_reference", false));
}

TEST(AbsoluteSwingReference, EasedDescentIsMonotoneAndVelocityMatchesPosition) {
  auto config = loadSwingTrajectorySettings(CUSTOM_DOG_CONTROL_NMPC_TASK_FILE, "swing_trajectory_config", false);
  // An old task omitting the soft profile retains its retimed cubic descent.
  config.slowApproach = false;
  config.softLandingApexPhase = 0.;
  config.descentEasing = .60;
  SwingTrajectoryPlanner eased(config, 4);
  config.descentEasing = 0.;
  SwingTrajectoryPlanner original(config, 4);
  for (auto* planner : {&eased, &original}) planner->update(TrotSchedule(), .026);
  const double h = 1e-6;
  for (int i = 1; i < 200; ++i) {
    const double t = .4 + .001 * i;
    const double z = eased.getZpositionConstraint(0, t);
    const double vz = eased.getZvelocityConstraint(0, t);
    if (i <= 100) EXPECT_NEAR(z, original.getZpositionConstraint(0, t), 1e-12);
    if (i > 100) {
      EXPECT_GT(z, .026 - 1e-12);
      EXPECT_LT(vz, 0.);
      EXPECT_NEAR(vz, (eased.getZpositionConstraint(0, t + h) -
                       eased.getZpositionConstraint(0, t - h)) / (2 * h), 1e-7);
    }
  }
  EXPECT_LT(std::abs(eased.getZvelocityConstraint(0, .58)),
            .85 * std::abs(original.getZvelocityConstraint(0, .58)));
  for (double invalid : {-0.01, 1.01, std::numeric_limits<double>::quiet_NaN()}) {
    config.descentEasing = invalid;
    EXPECT_THROW(SwingTrajectoryPlanner(config, 4), std::invalid_argument);
  }
  config.descentEasing = .5;
  config.touchDownVelocity = -.1;
  EXPECT_THROW(SwingTrajectoryPlanner(config, 4), std::invalid_argument);
}

TEST(AbsoluteSwingReference, EarlyApexTracksItsDerivativeAndBrakesBeforeTheScheduledContact) {
  TemporaryInfo task("swing_trajectory_config\n{\n liftOffVelocity 0.05\n touchDownVelocity 0.0\n"
                     " swingHeight 0.12\n swingTimeScale 0.15\n descentEasing 0.0\n softLandingApexPhase 0.42\n}\n");
  const auto config = loadSwingTrajectorySettings(task.path(), "swing_trajectory_config", false);
  SwingTrajectoryPlanner planner(config, 4);
  ASSERT_TRUE(planner.softLandingEnabled());
  EXPECT_FALSE(config.slowApproach);
  planner.update(TrotSchedule(), .026);
  for (size_t leg = 0; leg < 4; ++leg) {
    const double start = (leg == 0 || leg == 3) ? .4 : .2;
    const auto z = [&](double t) { return planner.getZpositionConstraint(leg, start + t); };
    const auto v = [&](double t) { return planner.getZvelocityConstraint(leg, start + t); };
    EXPECT_NEAR(v(1e-10), config.liftOffVelocity, 1e-7);
    EXPECT_NEAR(z(.084), .146, 1e-12);
    EXPECT_NEAR(v(.084), 0., 1e-10);
    for (int i = 1; i < 200; ++i) {
      const double t = i * .001;
      EXPECT_GE(z(t), .026 - 1e-12);
      EXPECT_LE(z(t), .146 + 1e-12);
      EXPECT_NEAR(v(t), (z(t + 1e-7) - z(t - 1e-7)) / 2e-7, 1e-6);
      EXPECT_LE(std::abs(v(t)), 2.14);
      if (i < 84) EXPECT_GT(v(t), 0.);
      if (i > 84) EXPECT_LT(v(t), 0.);
    }
    EXPECT_LT(std::abs(v(.180)), .15);
    EXPECT_LT(std::abs(v(.184)), .08);
    EXPECT_NEAR(v(.2 - 1e-6), 0., 1e-10);
    EXPECT_NEAR((v(.2 - 1e-6) - v(.2 - 2e-6)) / 1e-6, 0., 1e-5);
    EXPECT_NEAR(z(.2), .026, 1e-12);
    EXPECT_NEAR(v(.2), 0., 1e-10);
  }
}

TEST(AbsoluteSwingReference, SoftLandingUsesTheActualSwingDurationAndTargetPlane) {
  auto config = SwingConfig();
  config.softLandingApexPhase = .42;
  config.touchDownVelocity = 0.;
  SwingTrajectoryPlanner planner(config, 4);
  ModeSchedule schedule({.2, .32}, {15, 6, 15});
  feet_array_t<scalar_array_t> lift, land;
  lift.fill({.026, .026, .042});
  land.fill({.026, .042, .042});
  planner.update(schedule, lift, land);
  // 120 ms swing is scaled by 0.12/0.15. The final plane is above lift-off.
  EXPECT_NEAR(planner.getZpositionConstraint(0, .2 + .42 * .12), .042 + .080, 1e-10);
  EXPECT_NEAR(planner.getZpositionConstraint(0, .32 - 1e-8), .042, 1e-10);
  EXPECT_NEAR(planner.getZvelocityConstraint(0, .32 - 1e-8), 0., 1e-10);
  EXPECT_NEAR(planner.getZpositionConstraint(0, 1.5), .042, 1e-10);
  EXPECT_DOUBLE_EQ(planner.getZvelocityConstraint(0, 1.5), 0.);
}

TEST(AbsoluteSwingReference, SoftLandingRejectsInvalidApexOrConflictingTiming) {
  SwingTrajectoryPlanner::Config config;
  for (double bad : {-1., .39, .51, std::numeric_limits<double>::quiet_NaN()}) {
    config.softLandingApexPhase = bad;
    EXPECT_THROW(SwingTrajectoryPlanner(config, 4), std::invalid_argument);
  }
  config.softLandingApexPhase = .42;
  config.descentEasing = .6;
  EXPECT_THROW(SwingTrajectoryPlanner(config, 4), std::invalid_argument);
  config.descentEasing = 0.;
  config.touchDownVelocity = -.01;
  EXPECT_THROW(SwingTrajectoryPlanner(config, 4), std::invalid_argument);
}

TEST(AbsoluteSwingReference, DefaultStandingTrotReaches10cmAndHoldsThroughOverlap) {
  const auto config = loadSwingTrajectorySettings(
      CUSTOM_DOG_CONTROL_NMPC_TASK_FILE, "swing_trajectory_config", false);
  ASSERT_TRUE(config.slowApproach);
  EXPECT_DOUBLE_EQ(config.softLandingApexPhase, .40);
  EXPECT_DOUBLE_EQ(config.swingHeight, .10);
  EXPECT_DOUBLE_EQ(config.descentEasing, 0.);
  EXPECT_DOUBLE_EQ(config.touchDownVelocity, 0.);
  const auto settings = loadSwingReferenceSettings(CUSTOM_DOG_CONTROL_NMPC_TASK_FILE, "swing_reference", false);
  const double plane = settings.flatGroundFootCenterHeight;
  SwingTrajectoryPlanner planner(config, 4);
  planner.update(ModeSchedule({.30, .55, .60, .85, .90, 1.15}, {15, 9, 15, 6, 15, 9, 15}), plane);
  for (size_t leg = 0; leg < 4; ++leg) {
    const double start = (leg == 0 || leg == 3) ? .60 : .30;
    const auto z = [&](double t) { return planner.getZpositionConstraint(leg, start + t) - plane; };
    const auto v = [&](double t) { return planner.getZvelocityConstraint(leg, start + t); };
    EXPECT_NEAR(z(.100), .10, 1e-10);
    EXPECT_NEAR(v(.100), 0., 1e-10);
    EXPECT_NEAR(z(.184), .0132, 1e-10);
    EXPECT_NEAR(v(.184), -.50, 1e-10);
    EXPECT_NEAR(z(.275), 0., 1e-10);
    EXPECT_NEAR(v(.275), 0., 1e-10);
    for (int ms = 1; ms < 250; ++ms) {
      const double t = ms * .001;
      if (ms < 100) EXPECT_GT(v(t), 0.);
      if (ms > 100) EXPECT_LT(v(t), 0.);
      EXPECT_GE(z(t), -1e-12);
      EXPECT_LE(z(t), .10 + 1e-12);
    }
    // Compare speed at equal clearance, independent of scheduled touchdown.
    for (const auto& [gap, limit] : {std::pair{.030, 1.20}, {.025, 1.02}, {.020, .78},
                                     {.010, .48}, {.005, .35}}) {
      double lo = .100, hi = .250;
      for (int i = 0; i < 35; ++i) {
        const double mid = .5 * (lo + hi);
        if (z(mid) > gap) lo = mid;
        else hi = mid;
      }
      EXPECT_LT(-v(hi), limit) << "gap " << gap;
      if (gap == .020) EXPECT_GT(.250 - hi, .065);
    }
    for (int i = 1; i < 1500; ++i) {
      const double t = .100 + i * .0001;
      EXPECT_NEAR(v(t), (z(t + 1e-7) - z(t - 1e-7)) / 2e-7, 1e-6);
      EXPECT_LE(std::abs(v(t)), 1.37);
      EXPECT_LE(std::abs((v(t + 1e-7) - v(t - 1e-7)) / 2e-7), 70.);
    }
    for (double x : {.18, .36, .56}) {
      const double t = .100 + .150 * x, h = 1e-7;
      EXPECT_NEAR((v(t) - v(t - h)) / h, (v(t + h) - v(t)) / h, .003);
    }
    EXPECT_LT(std::abs(v(.210)), .38);
    EXPECT_LT(std::abs(v(.230)), .067);
    EXPECT_LT(std::abs(v(.240)), .010);
    EXPECT_NEAR(v(.250 - 1e-6), 0., 1e-10);
    EXPECT_NEAR((v(.250 - 1e-6) - v(.250 - 2e-6)) / 1e-6, 0., 1e-5);
    EXPECT_NEAR(z(.250), 0., 1e-10);
  }
}

TEST(AbsoluteSwingReference, SlowApproachRequiresEarlyApexAndScalesAboveRaisedLanding) {
  auto config = SwingConfig();
  config.touchDownVelocity = 0.;
  config.slowApproach = true;
  EXPECT_THROW(SwingTrajectoryPlanner(config, 4), std::invalid_argument);
  config.softLandingApexPhase = .40;
  SwingTrajectoryPlanner planner(config, 4);
  feet_array_t<scalar_array_t> lift, land;
  lift.fill({.026, .026, .042});
  land.fill({.026, .042, .042});
  planner.update(ModeSchedule({.2, .32}, {15, 6, 15}), lift, land);
  const double apex = .248, duration = .072;
  EXPECT_NEAR(planner.getZpositionConstraint(0, apex), .122, 1e-12);
  for (int i = 1; i < 100; ++i) {
    const double t = apex + duration * .01 * i;
    const auto z = [&](double s) { return planner.getZpositionConstraint(0, s); };
    EXPECT_GE(z(t), .042);
    EXPECT_NEAR(planner.getZvelocityConstraint(0, t), (z(t + 1e-7) - z(t - 1e-7)) / 2e-7, 1e-6);
  }
  EXPECT_NEAR(planner.getZpositionConstraint(0, .32), .042, 1e-12);
  EXPECT_NEAR(planner.getZvelocityConstraint(0, .32), 0., 1e-12);
  EXPECT_DOUBLE_EQ(planner.getZvelocityConstraint(0, .4), 0.);
}

TEST(AbsoluteSwingReference, SphereCenterPlaneMakesTenCentimeterClearancePeakAtPointOneTwoSixMeters) {
  SwingTrajectoryPlanner planner(SwingConfig(), 4);
  planner.update(TrotSchedule(), .026);
  // FR/RL swing in .4-.6, FL/RR swing in .2-.4.
  for (const auto leg : {0u, 3u}) EXPECT_NEAR(planner.getZpositionConstraint(leg, .5), .126, 1e-12);
  for (const auto leg : {1u, 2u}) EXPECT_NEAR(planner.getZpositionConstraint(leg, .3), .126, 1e-12);
  EXPECT_NEAR(planner.getZpositionConstraint(1, .2), .026, 1e-12);
  EXPECT_NEAR(planner.getZpositionConstraint(1, .4), .026, 1e-12);
  EXPECT_NEAR(planner.getZpositionConstraint(0, .3), .026, 1e-12);
  EXPECT_NEAR(planner.getZvelocityConstraint(1, .3), 0., 1e-12);
}

TEST(AbsoluteSwingReference, ReplanningFromDifferentObservedHeightsKeepsTheAbsolutePlaneAndApex) {
  auto planner = std::make_shared<SwingTrajectoryPlanner>(SwingConfig(), 4);
  ReferenceManagerProbe manager(MakeGaitSchedule(), planner, .026);
  TargetTrajectories targets;
  ModeSchedule schedule;
  for (const double observedHeight : {.34, .30, .38}) {
    vector_t observedState = vector_t::Zero(24);
    observedState(8) = observedHeight;
    manager.modifyReferences(.2, .6, observedState, targets, schedule);
    EXPECT_DOUBLE_EQ(manager.getFlatGroundFootCenterHeight(), .026);
    EXPECT_NEAR(planner->getZpositionConstraint(1, .3), .126, 1e-12);
  }
}

TEST(AbsoluteSwingReference, RepeatedStanceExportsNoSolverEventsAcrossRollingHorizons) {
  const ModeSequenceTemplate stance({0., .4}, {15});
  auto gait = std::make_shared<GaitSchedule>(ModeSchedule({.4}, {15, 15}), stance, 0.);
  auto planner = std::make_shared<SwingTrajectoryPlanner>(SwingConfig(), 4);
  SwitchedModelReferenceManager manager(gait, planner, .026);
  for (const double start : {0., .64, 1.55, 3.41}) {
    manager.preSolverRun(start, start + 1.0, vector_t::Zero(24));
    const auto& schedule = manager.getModeSchedule();
    ASSERT_EQ(schedule.modeSequence, (size_array_t{15}));
    EXPECT_TRUE(schedule.eventTimes.empty());
    const auto& timing = manager.getGaitTimingSchedule();
    const auto next = std::upper_bound(timing.eventTimes.begin(), timing.eventTimes.end(), start + 1e-6);
    ASSERT_NE(next, timing.eventTimes.end());
    EXPECT_NEAR(*next, .4 * (std::floor(start / .4) + 1.), 1e-12);
    EXPECT_TRUE(std::all_of(timing.modeSequence.begin(), timing.modeSequence.end(),
                           [](size_t mode) { return mode == 15; }));
    const auto grid = timeDiscretizationWithEvents(start, start + 1.0, .015, schedule.eventTimes);
    EXPECT_TRUE(toPostEventIndices(grid).empty());
    for (size_t leg = 0; leg < 4; ++leg) {
      EXPECT_NEAR(planner->getZpositionConstraint(leg, start + .4), .026, 1e-12);
      EXPECT_NEAR(planner->getZvelocityConstraint(leg, start + .4), 0., 1e-12);
    }
  }
}

TEST(AbsoluteSwingReference, TrotInsertionUsesTheStandingCadenceWithoutPublishingItsDummyEvents) {
  const ModeSequenceTemplate stance({0., .4}, {15});
  auto gait = std::make_shared<GaitSchedule>(ModeSchedule({.4}, {15, 15}), stance, 0.);
  auto planner = std::make_shared<SwingTrajectoryPlanner>(SwingConfig(), 4);
  SwitchedModelReferenceManager manager(gait, planner, .026);
  constexpr double start = .47;
  constexpr double final = 1.47;
  manager.preSolverRun(start, final, vector_t::Zero(24));
  ASSERT_TRUE(manager.getModeSchedule().eventTimes.empty());
  const auto& timing = manager.getGaitTimingSchedule();
  const auto next = std::upper_bound(timing.eventTimes.begin(), timing.eventTimes.end(), start + 1e-6);
  ASSERT_NE(next, timing.eventTimes.end());
  EXPECT_NEAR(*next, .8, 1e-12);

  const ModeSequenceTemplate trot({0., .14, .20, .34, .40}, {9, 15, 6, 15});
  gait->insertModeSequenceTemplate(trot, *next, final);
  manager.preSolverRun(.48, 1.48, vector_t::Zero(24));
  const auto& schedule = manager.getModeSchedule();
  ASSERT_GE(schedule.eventTimes.size(), 4u);
  EXPECT_NEAR(schedule.eventTimes[0], .80, 1e-12);
  EXPECT_NEAR(schedule.eventTimes[1], .94, 1e-12);
  EXPECT_NEAR(schedule.eventTimes[2], 1.00, 1e-12);
  EXPECT_NEAR(schedule.eventTimes[3], 1.14, 1e-12);
  EXPECT_EQ(schedule.modeAtTime(.7), 15);
  EXPECT_EQ(schedule.modeAtTime(.85), 9);
  EXPECT_EQ(schedule.modeAtTime(.97), 15);
  EXPECT_EQ(schedule.modeAtTime(1.05), 6);
  EXPECT_NEAR(planner->getZpositionConstraint(1, .7), .026, 1e-12);
  EXPECT_GT(planner->getZpositionConstraint(1, .87), .026);
}

TEST(AbsoluteSwingReference, StopExtendsTheFirstReachableOverlapWithoutAnotherLiftOff) {
  const auto trot = custom_dog_control::MakeTrotContactSchedule(.60, .05, 9);
  const ModeSequenceTemplate stance({0., .60}, {15});
  // The first diagonal starts at .10 and lands at .35. Its overlap ends at .40.
  for (const double now : {.20, .355, .366, .380}) {
    SCOPED_TRACE(now);
    const double end = now + 1.;
    auto gait = std::make_shared<GaitSchedule>(ModeSchedule({.10}, {15, 15}),
                                               ModeSequenceTemplate(trot.times, trot.modes), .10);
    auto planner = std::make_shared<SwingTrajectoryPlanner>(SwingConfig(), 4);
    SwitchedModelReferenceManager manager(gait, planner, .026);
    manager.preSolverRun(now, end, vector_t::Zero(24));
    const auto& timing = manager.getGaitTimingSchedule();
    const auto next = std::upper_bound(timing.eventTimes.begin(), timing.eventTimes.end(), now + 1e-6);
    ASSERT_NE(next, timing.eventTimes.end());
    ASSERT_EQ(manager.getModeSchedule().modeAtTime(.50), 6u);
    const auto transition = custom_dog_control::GaitTransitionTime(
        custom_dog_control::GaitRequest::Stance, next - timing.eventTimes.begin(), timing.eventTimes,
        timing.modeSequence, now, end, 50.);
    gait->insertModeSequenceTemplate(stance, transition, end);
    // Refresh the solver-facing schedule in the same solve, including the swing planner.
    manager.preSolverRun(now, end, vector_t::Zero(24));
    const auto& schedule = manager.getModeSchedule();
    const bool committed = now > .37;  // Less than 30 ms until the next lift-off.
    const auto expected = committed ? size_array_t{15, 9, 15, 6, 15} : size_array_t{15, 9, 15};
    ASSERT_EQ(schedule.modeSequence, expected);
    ASSERT_EQ(schedule.eventTimes.size() + 1, expected.size());
    EXPECT_NEAR(schedule.eventTimes[0], .10, 1e-12);
    EXPECT_NEAR(schedule.eventTimes[1], .35, 1e-12);
    if (committed) {
      EXPECT_NEAR(schedule.eventTimes[2], .40, 1e-12);
      EXPECT_NEAR(schedule.eventTimes[3], .65, 1e-12);
      EXPECT_GT(planner->getZpositionConstraint(0, .50), .026);
    }
    for (const double t : {schedule.eventTimes.back() + .004, .85, end}) {
      EXPECT_EQ(schedule.modeAtTime(t), 15u);
      for (size_t leg = 0; leg < 4; ++leg) {
        EXPECT_NEAR(planner->getZpositionConstraint(leg, t), .026, 1e-12);
        EXPECT_NEAR(planner->getZvelocityConstraint(leg, t), 0., 1e-12);
      }
    }
  }
}

TEST(AbsoluteSwingReference, OnlyRealTrotBoundariesReachTheSolverAndSwingPlanner) {
  ModeSchedule seeded({.1, .2, .34, .4, .54, .60, .75, .8},
                      {15, 15, 9, 15, 6, 15, 15, 15, 15});
  auto gait = std::make_shared<GaitSchedule>(
      seeded, ModeSequenceTemplate({0., .4}, {15}), 0.);
  auto planner = std::make_shared<SwingTrajectoryPlanner>(SwingConfig(), 4);
  SwitchedModelReferenceManager manager(gait, planner, .026);
  manager.preSolverRun(.1, .65, vector_t::Zero(24));
  const auto& schedule = manager.getModeSchedule();
  ASSERT_EQ(schedule.eventTimes, (scalar_array_t{.2, .34, .4, .54}));
  ASSERT_EQ(schedule.modeSequence, (size_array_t{15, 9, 15, 6, 15}));
  const auto grid = timeDiscretizationWithEvents(.1, .65, .015, schedule.eventTimes);
  const auto postEvents = toPostEventIndices(grid);
  ASSERT_EQ(postEvents.size(), schedule.eventTimes.size());
  for (size_t event = 0; event < postEvents.size(); ++event) {
    EXPECT_DOUBLE_EQ(grid[postEvents[event]].time, schedule.eventTimes[event]);
  }
  EXPECT_EQ(schedule.modeAtTime(.37), 15);
  EXPECT_GT(planner->getZpositionConstraint(1, .27), .026);
  EXPECT_GT(planner->getZpositionConstraint(0, .47), .026);
  EXPECT_NEAR(planner->getZpositionConstraint(1, .37), .026, 1e-12);
}

TEST(AbsoluteSwingReference, ShortSwingRetainsUpstreamHeightScalingInsteadOfPromisingAnUnreachableFixedApex) {
  SwingTrajectoryPlanner planner(SwingConfig(), 4);
  planner.update(ModeSchedule({.2, .3}, {15, 9, 15}), .026);
  EXPECT_NEAR(planner.getZpositionConstraint(1, .25), .026 + .10 * (.10 / .15), 1e-12);
}

TEST(AbsoluteSwingReference, ZeroGainExactlyRetainsVelocityOnlyConstraintAndIgnoresHeightError) {
  CartesianFootKinematics kinematics;
  EndEffectorLinearConstraint constraint(kinematics, 1, makeSwingNormalVelocityConstraintConfig(.126, -.1, 0.));
  vector_t state = (vector_t(3) << 100., -200., -.4).finished();
  vector_t input = (vector_t(3) << 3., 4., -.1).finished();
  EXPECT_DOUBLE_EQ(constraint.getValue(0., state, input, PreComputation())(0), 0.);
  const auto linear = constraint.getLinearApproximation(0., state, input, PreComputation());
  EXPECT_DOUBLE_EQ(linear.dfdx.norm(), 0.);
  EXPECT_DOUBLE_EQ(linear.dfdu(0, 2), 1.);
}

TEST(AbsoluteSwingReference, OneCentimeterHeightErrorWithGainTwentyAddsPointTwoMetersPerSecondUpward) {
  CartesianFootKinematics kinematics;
  EndEffectorLinearConstraint constraint(kinematics, 1, makeSwingNormalVelocityConstraintConfig(.126, .3, 20.));
  vector_t state = (vector_t(3) << 100., -200., .116).finished();
  vector_t input = (vector_t(3) << 5., -6., .3).finished();
  EXPECT_NEAR(constraint.getValue(0., state, input, PreComputation())(0), -.2, 1e-12);
  input(2) = .5;
  EXPECT_NEAR(constraint.getValue(0., state, input, PreComputation())(0), 0., 1e-12);
  state(2) = .136;
  input(2) = .1;
  EXPECT_NEAR(constraint.getValue(0., state, input, PreComputation())(0), 0., 1e-12);
  const auto linear = constraint.getLinearApproximation(0., state, input, PreComputation());
  EXPECT_DOUBLE_EQ(linear.dfdx(0, 2), 20.);
  EXPECT_DOUBLE_EQ(linear.dfdu(0, 2), 1.);
  EXPECT_DOUBLE_EQ(linear.dfdx.leftCols(2).norm(), 0.);
  EXPECT_DOUBLE_EQ(linear.dfdu.leftCols(2).norm(), 0.);
}

TEST(AbsoluteSwingReference, IdealRecoveryDecaysAbsoluteErrorAcrossRepeatedObservationReanchors) {
  CartesianFootKinematics kinematics;
  EndEffectorLinearConstraint constraint(kinematics, 1, makeSwingNormalVelocityConstraintConfig(.126, 0., 20.));
  vector_t state = (vector_t(3) << 0., 0., .026).finished();
  vector_t input = vector_t::Zero(3);
  for (int replan = 0; replan < 10; ++replan) {
    // Solve the actual linear constraint for vz at the freshly re-anchored observed position.
    const auto linear = constraint.getLinearApproximation(0., state, input, PreComputation());
    input(2) = -linear.f(0) / linear.dfdu(0, 2);
    EXPECT_GT(input(2), 0.);
    EXPECT_NEAR(constraint.getValue(0., state, input, PreComputation())(0), 0., 1e-12);
    state(2) += .02 * input(2);
    input.setZero();
  }
  EXPECT_NEAR(.126 - state(2), .10 * std::pow(.6, 10), 1e-12);
}

TEST(AbsoluteSwingReference, SwingRestorationIsInactiveForEveryPlannedSupportLeg) {
  auto planner = std::make_shared<SwingTrajectoryPlanner>(SwingConfig(), 4);
  SwitchedModelReferenceManager manager(MakeGaitSchedule(), planner, .026);
  manager.setModeSchedule(TrotSchedule());
  CartesianFootKinematics kinematics;
  EndEffectorLinearConstraint::Config supportConfig;
  supportConfig.b = vector_t::Zero(3);
  supportConfig.Av = matrix_t::Identity(3, 3);
  for (const double time : {.1, .3, .5, .7, .9}) {
    const auto contactFlags = manager.getContactFlags(time);
    for (size_t leg = 0; leg < 4; ++leg) {
      NormalVelocityConstraintCppAd normal(manager, kinematics, leg);
      ZeroVelocityConstraintCppAd support(manager, kinematics, leg, supportConfig);
      EXPECT_EQ(normal.isActive(time), !contactFlags[leg]);
      EXPECT_EQ(support.isActive(time), contactFlags[leg]);
      // With the unchanged stance gain of zero, a nonzero world foot-center height is not pulled toward z=0.
      const vector_t state = (vector_t(3) << .2, -.3, .026).finished();
      const vector_t input = vector_t::Zero(3);
      EXPECT_DOUBLE_EQ(support.getValue(time, state, input, PreComputation()).norm(), 0.);
    }
  }
}

TEST(AbsoluteSwingReference, DirectInvalidConstraintArgumentsAndNonfinitePlaneAreRejected) {
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(makeSwingNormalVelocityConstraintConfig(nan, 0., 20.), std::invalid_argument);
  EXPECT_THROW(makeSwingNormalVelocityConstraintConfig(.126, nan, 20.), std::invalid_argument);
  EXPECT_THROW(makeSwingNormalVelocityConstraintConfig(.126, 0., nan), std::invalid_argument);
  EXPECT_THROW(makeSwingNormalVelocityConstraintConfig(.126, 0., -1.), std::invalid_argument);
  EXPECT_THROW(SwitchedModelReferenceManager(MakeGaitSchedule(), std::make_shared<SwingTrajectoryPlanner>(SwingConfig(), 4), nan),
               std::invalid_argument);
}

}  // namespace
}  // namespace legged_robot
}  // namespace ocs2
