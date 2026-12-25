#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

#include "custom_dog_control/control/JointVelocityReferenceLimiter.hpp"
#include "custom_dog_control/control/RearTouchdownHandoff.hpp"
#include "custom_dog_control/control/StanceJointReference.hpp"
#include "custom_dog_control/control/SwingCalfBrake.hpp"

namespace custom_dog_control {
namespace {

using JointArray = JointVelocityReferenceLimiter::JointArray;

JointArray Filled(double value) {
  JointArray result;
  result.fill(value);
  return result;
}

TEST(RearTouchdownHandoff, OnlyIncomingRearLegRejoinsMovingPolicyOverFortyMilliseconds) {
  constexpr double dt = .004;
  for (const auto mode : {kTrotFrRlMode, kTrotFlRrMode}) {
    RearTouchdownHandoff handoff;
    const auto next = mode == kTrotFrRlMode ? kTrotFlRrMode : kTrotFrRlMode;
    EXPECT_FALSE(handoff.BeginTick(mode, true, dt));
    EXPECT_FALSE(handoff.BeginTick(mode, true, dt));
    StanceJointReference joint{.4, .5};
    for (int tick = 1; tick < 10; ++tick) {
      ASSERT_TRUE(handoff.BeginTick(next, true, dt));
      EXPECT_EQ(handoff.leg(), mode == kTrotFrRlMode ? 2u : 3u);
      const double target = .5 + .5 * tick * dt;
      const auto command = handoff.Blend(0, joint, {target, .5}, -.8, .8, 6.);
      const auto front = handoff.Blend(3, {-.4, -.5}, {-target, -.5}, -.8, .8, 6.);
      EXPECT_NEAR(command.position, -front.position, 1e-10);
      EXPECT_GT(command.position, joint.position);
      EXPECT_LT(command.position, target);
      EXPECT_LE(command.velocity, 6.);
      if (tick == 1) EXPECT_LT(command.position - joint.position, .003);
      if (tick == 9) EXPECT_LT(target - command.position, .001);
      joint = command;
    }
    EXPECT_FALSE(handoff.BeginTick(next, true, dt));
    EXPECT_FALSE(handoff.BeginTick(next, true, dt));
  }
}

TEST(RearTouchdownHandoff, RespectsJointLimitsAndDropsStaleSwingHistory) {
  RearTouchdownHandoff handoff;
  constexpr double dt = .004;
  EXPECT_FALSE(handoff.BeginTick(kTrotFrRlMode, false, dt));
  EXPECT_FALSE(handoff.BeginTick(kTrotFlRrMode, true, dt));
  ASSERT_TRUE(handoff.BeginTick(kTrotFrRlMode, true, dt));
  const auto bounded = handoff.Blend(1, {.8, 1.}, {.8, 1.}, -.8, .8, 2.);
  EXPECT_DOUBLE_EQ(bounded.position, .8);
  EXPECT_DOUBLE_EQ(bounded.velocity, 0.);
  EXPECT_FALSE(handoff.BeginTick(kStanceMode, false, dt));
  EXPECT_FALSE(handoff.BeginTick(kTrotFlRrMode, true, dt));
  EXPECT_FALSE(handoff.BeginTick(kTrotFrRlMode, true, .015));
  EXPECT_FALSE(handoff.BeginTick(kTrotFrRlMode, true, dt));
  handoff.Reset();
  EXPECT_FALSE(handoff.BeginTick(kTrotFlRrMode, true, dt));
}

TEST(SwingCalfBrake, NearLimitBrakesTheSharedPositionVelocityPair) {
  SwingCalfBrake brake;
  const double dt = .004;
  StanceJointReference previous{-1.83, 13.};
  const auto result = brake.Advance(previous, {-1.76, 13.}, -1.79, 14.,
                                    -2.727, -.938, -2.677, -.988, 15., 400., dt);
  ASSERT_TRUE(result);
  EXPECT_LT(result->velocity, 13.);
  EXPECT_GE(result->velocity, previous.velocity - 400.*dt);
  EXPECT_DOUBLE_EQ(result->position, previous.position + .5 * (previous.velocity + result->velocity) * dt);
  const auto inward = brake.Advance(*result, {-1.90, -9.}, -1.76, 11.,
                                    -2.727, -.938, -2.677, -.988, 15., 400., dt);
  ASSERT_TRUE(inward);
  EXPECT_LT(inward->velocity, result->velocity);
  brake.Reset();
  EXPECT_FALSE(brake.Advance(*inward, {-1.90, -3.}, -1.75, 3.,
                             -2.727, -.938, -2.677, -.988, 15., 400., dt));
}

TEST(SwingCalfBrake, PassesUsualSwingAndBrakesBothDirectionalLimits) {
  SwingCalfBrake brake;
  EXPECT_FALSE(brake.Advance({-1.70, 2.}, {-1.692, 2.}, -1.7, 1.5,
                             -2.727, -.938, -2.677, -.988, 15., 400., .004));
  const auto result = brake.Advance({-2.42, -8.}, {-2.45, -8.}, -2.40, -10.,
                                    -2.727, -.938, -2.677, -.988, 15., 400., .004);
  ASSERT_TRUE(result);
  EXPECT_GT(result->velocity, -8.);
  EXPECT_GT(result->position, -2.677);
}

TEST(JointVelocityReferenceLimiter, FirstNonzeroFrameSeedsExactly) {
  JointVelocityReferenceLimiter limiter;
  JointArray raw;
  for (std::size_t i = 0; i < kJointCount; ++i) raw[i] = -3.0 + .5 * i;
  const auto result = limiter.Update(raw, Filled(100.0), .002);
  ASSERT_TRUE(result);
  EXPECT_EQ(*result, raw);
}

TEST(JointVelocityReferenceLimiter, ContactReversalRespectsEachJointAcceleration) {
  JointVelocityReferenceLimiter limiter;
  JointArray limits;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    limits[i] = i % 3 == 0 ? 100.0 : (i % 3 == 1 ? 200.0 : 400.0);
  }
  const auto initial = Filled(-2.5);
  ASSERT_TRUE(limiter.Update(initial, limits, .002));
  const auto result = limiter.Update(Filled(1.0), limits, .002);
  ASSERT_TRUE(result);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    EXPECT_NEAR((*result)[i], initial[i] + limits[i] * .002, 1e-12);
    EXPECT_LT((*result)[i], 1.0);
  }
  const auto reverse = limiter.Update(Filled(-10.0), limits, .001);
  ASSERT_TRUE(reverse);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    EXPECT_NEAR((*reverse)[i], (*result)[i] - limits[i] * .001, 1e-12);
  }
}

TEST(JointVelocityReferenceLimiter, SmallChangesReachRawTargetWithoutOvershoot) {
  JointVelocityReferenceLimiter limiter;
  ASSERT_TRUE(limiter.Update(Filled(0.0), Filled(100.0), .002));
  const auto positive = limiter.Update(Filled(.1), Filled(100.0), .002);
  ASSERT_TRUE(positive);
  EXPECT_EQ(*positive, Filled(.1));
  const auto negative = limiter.Update(Filled(-.1), Filled(100.0), .004);
  ASSERT_TRUE(negative);
  EXPECT_EQ(*negative, Filled(-.1));
}

TEST(JointVelocityReferenceLimiter, DisabledJointsPassRawAndRefreshHistory) {
  JointVelocityReferenceLimiter limiter;
  ASSERT_TRUE(limiter.Update(Filled(0.0), Filled(100.0), .002));
  auto limits = Filled(100.0);
  limits[0] = 0.0;
  const auto mixed = limiter.Update(Filled(3.0), limits, .002);
  ASSERT_TRUE(mixed);
  EXPECT_DOUBLE_EQ((*mixed)[0], 3.0);
  EXPECT_DOUBLE_EQ((*mixed)[1], .2);
  const auto reenabled = limiter.Update(Filled(4.0), Filled(100.0), .002);
  ASSERT_TRUE(reenabled);
  EXPECT_NEAR((*reenabled)[0], 3.2, 1e-12);
  EXPECT_NEAR((*reenabled)[1], .4, 1e-12);
}

TEST(JointVelocityReferenceLimiter, ResetSeedsNewEpochInsteadOfBridgingOldVelocity) {
  JointVelocityReferenceLimiter limiter;
  ASSERT_TRUE(limiter.Update(Filled(5.0), Filled(100.0), .002));
  limiter.Reset();
  const auto result = limiter.Update(Filled(-5.0), Filled(100.0), .002);
  ASSERT_TRUE(result);
  EXPECT_EQ(*result, Filled(-5.0));
}

TEST(JointVelocityReferenceLimiter, InvalidPeriodsRejectFrameAndInvalidateHistory) {
  const std::array<double, 5> invalid_periods{
      0.0, -.002, .2, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()};
  for (double dt : invalid_periods) {
    JointVelocityReferenceLimiter limiter;
    ASSERT_TRUE(limiter.Update(Filled(1.0), Filled(100.0), .002));
    EXPECT_FALSE(limiter.Update(Filled(8.0), Filled(100.0), dt));
    const auto resumed = limiter.Update(Filled(-3.0), Filled(100.0), .002);
    ASSERT_TRUE(resumed);
    EXPECT_EQ(*resumed, Filled(-3.0));
  }
}

TEST(JointVelocityReferenceLimiter, InvalidLastJointRejectsEntireFrameAndReseeds) {
  for (double bad : {std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    JointVelocityReferenceLimiter limiter;
    ASSERT_TRUE(limiter.Update(Filled(0.0), Filled(100.0), .002));
    auto raw = Filled(10.0);
    raw.back() = bad;
    EXPECT_FALSE(limiter.Update(raw, Filled(100.0), .002));
    const auto resumed = limiter.Update(Filled(-4.0), Filled(100.0), .002);
    ASSERT_TRUE(resumed);
    EXPECT_EQ(*resumed, Filled(-4.0));
  }
}

TEST(JointVelocityReferenceLimiter, InvalidLimitCannotDisableProtectionSilently) {
  for (double bad : {-1.0, std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    JointVelocityReferenceLimiter limiter;
    ASSERT_TRUE(limiter.Update(Filled(0.0), Filled(100.0), .002));
    auto limits = Filled(100.0);
    limits.back() = bad;
    EXPECT_FALSE(limiter.Update(Filled(10.0), limits, .002));
    const auto resumed = limiter.Update(Filled(2.0), Filled(100.0), .002);
    ASSERT_TRUE(resumed);
    EXPECT_EQ(*resumed, Filled(2.0));
  }
}

TEST(StanceJointReference, PositionAndVelocityStayPairedAcrossPolicyReplacement) {
  constexpr double period = .004;
  StanceJointReference reference{0.10, 0.0};
  for (int step = 0; step < 500; ++step) {
    const double goal = step < 20 ? .23 : -.15;
    const auto next = AdvanceStanceJointReference(reference, goal, -.5, .5, period);
    EXPECT_NEAR(next.position - reference.position,
                0.5 * (reference.velocity + next.velocity) * period, 1e-12);
    EXPECT_LE(std::abs(next.velocity - reference.velocity), .16 + 1e-12);
    EXPECT_LE(std::abs(next.velocity), 2.0);
    reference = next;
  }
  EXPECT_NEAR(reference.position, -.15, 1e-6);
  EXPECT_NEAR(reference.velocity, 0.0, 1e-6);
}

TEST(StanceJointReference, KeepsThePreviousTrotVelocityAsTheStartingPoint) {
  const StanceJointReference previous{.1, 2.5};
  const auto next = AdvanceStanceJointReference(previous, -.1, -.5, .5, .004);
  EXPECT_NEAR(next.velocity, 2.34, 1e-12);
  EXPECT_NEAR(next.position, .10968, 1e-12);
}

TEST(StanceJointReference, AJointLimitOverridesInheritedMotion) {
  const auto at_upper = AdvanceStanceJointReference({.49, 3.0}, .50, -.5, .5, .004);
  EXPECT_DOUBLE_EQ(at_upper.position, .50);
  EXPECT_DOUBLE_EQ(at_upper.velocity, 0.0);
  const auto at_lower = AdvanceStanceJointReference({-.49, -3.0}, -.50, -.5, .5, .004);
  EXPECT_DOUBLE_EQ(at_lower.position, -.50);
  EXPECT_DOUBLE_EQ(at_lower.velocity, 0.0);
}

}  // namespace
}  // namespace custom_dog_control
