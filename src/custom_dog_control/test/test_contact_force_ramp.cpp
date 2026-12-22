#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "custom_dog_control/control/ContactForceRamp.hpp"
#include "custom_dog_control/control/ContactForceReference.hpp"
#include "custom_dog_control/control/StanceContactTransfer.hpp"
#include "custom_dog_control/control/StanceForeAftHold.hpp"
#include "custom_dog_control/control/StanceLoadBalance.hpp"

namespace custom_dog_control {
namespace {
FootVerticalKinematics FeetOnPlane(double slope_x, double slope_y) {
  FootVerticalKinematics feet;
  feet.valid = feet.horizontal_valid = true;
  feet.horizontal_m = {{{.20, -.15}, {.20, .15}, {-.20, -.15}, {-.20, .15}}};
  for (std::size_t i = 0; i < kLegCount; ++i) {
    feet.height_m[i] = -.32 + slope_x * feet.horizontal_m[i][0] +
        slope_y * feet.horizontal_m[i][1];
  }
  return feet;
}

void ObserveQuietStance(StanceGroundPlaneReference& ground, const FootVerticalKinematics& feet) {
  for (int i = 0; i < 100; ++i) ground.Observe(feet, .004, true);
}
}  // namespace

TEST(StopTransfer, DescentOnlyDuringFinalSwingDoesNotGrantSupport) {
  StanceContactTransfer transfer;
  PolicySample p;
  p.valid = true;
  p.mode = kTrotFrRlMode;
  p.next_contact_mode = kTrotFlRrMode;
  p.time_to_contact_change_s = .081;
  transfer.PrepareLanding(true, p, .004);
  const auto& out = transfer.output();
  EXPECT_EQ(out.descent.mode, kStanceMode);
  p.time_to_contact_change_s = .08;
  for (int i = 0; i <= 20; ++i) {
    ++p.sequence;
    p.time_to_contact_change_s = .004 * (20 - i);
    const double previous = out.descent.depth_m;
    transfer.PrepareLanding(true, p, i == 2 ? .1 : .004);
    EXPECT_FALSE(out.active);
    EXPECT_EQ(out.contactMode(), 0u);
    EXPECT_EQ(out.wbcContactMode(), 0u);
    EXPECT_GE(out.descent.depth_m, previous);
    EXPECT_LE(out.descent.depth_m - previous, .004 * .22);
    EXPECT_LE(out.descent.speed_mps, .22);
  }
  EXPECT_NEAR(out.descent.depth_m, .0115, 1e-9);
  p.mode = kTrotFlRrMode;
  p.next_contact_mode = kStanceMode;
  transfer.PrepareLanding(true, p, .004);
  EXPECT_EQ(out.descent.depth_m, 0.);
  transfer.PrepareLanding(true, p, .004);
  EXPECT_GT(out.descent.depth_m, 0.);
  transfer.PrepareLanding(false, p, .004);
  EXPECT_EQ(out.descent.depth_m, 0.);
  p.time_to_contact_change_s = std::numeric_limits<double>::quiet_NaN();
  transfer.PrepareLanding(true, p, .004);
  EXPECT_EQ(out.descent.mode, kStanceMode);
  transfer.Start(6, std::nullopt, true);
  p.time_to_contact_change_s = .020;
  for (int i = 0; i < 5; ++i) transfer.PrepareLanding(true, p, .004);
  EXPECT_EQ(out.descent.depth_m, 0.);
  EXPECT_EQ(out.contactMode(), 6u);
}

TEST(StopTransfer, BothReturningFeetMustCarryEvenWithoutAPriorityFoot) {
  for (auto mode : {kTrotFlRrMode, kTrotFrRlMode}) {
    auto feet = FeetOnPlane(0., 0.);
    feet.com_xy = std::array<double, 2>{0., 0.};
    StanceContactTransfer transfer;
    transfer.Start(mode, std::nullopt, true);
    const auto& out = transfer.output();
    for (int i = 0; i < 20; ++i) transfer.Advance(feet, .004, true, true);
    ASSERT_FALSE(out.priority_leg);
    ASSERT_EQ(out.contactMode(), kStanceMode);
    for (int leg = 0; leg < 4; ++leg) {
      if (ContactFlags(mode)[leg]) continue;
      std::array<double, 4> solved{50., 50., 50., 50.};
      solved[leg] = 0.;
      for (int i = 0; i < 4; ++i) {
        transfer.ObserveSolution(true, solved, 148., .004);
        transfer.Advance(feet, .004, true, true);
        EXPECT_FALSE(out.complete);
        EXPECT_EQ(out.min_return_ratio, 0.);
        EXPECT_EQ(out.supported_s, 0.);
      }
      EXPECT_TRUE(out.redistribute);
    }
    // The two returning legs carry enough individually but the total is low.
    for (int i = 0; i < 5; ++i) {
      transfer.ObserveSolution(true, {30., 30., 30., 30.}, 148., .004);
      transfer.Advance(feet, .004, true, true);
      EXPECT_FALSE(out.complete);
    }
    transfer.ObserveSolution(true, {37., 37., 37., 37.}, 148., .004);
    transfer.Advance(feet, .004, true, true);
    transfer.ObserveSolution(false, {37., 37., 37., 37.}, 148., .004);
    EXPECT_EQ(out.supported_s, 0.);
    EXPECT_FALSE(out.complete);
    transfer.Reset();
    EXPECT_FALSE(out.redistribute);
  }
}

TEST(StopTransfer, RedistributesOnlyAcrossQualifiedFeetIncludingNewSupports) {
  const StanceFeet arms{{{.20, -.15, 0.}, {.20, .15, 0.}, {-.20, -.15, 0.}, {-.20, .15, 0.}}};
  const ContactForces target{4., 1., 20., 0., 0., 0., 0., 0., 4., -10., 1., 70.};
  auto balanced = BalanceStopSupport(arms, target, {1., 0., .2, 1.}, {60., 0., 8., 120.}, 148.);
  ASSERT_TRUE(balanced);
  EXPECT_EQ((*balanced)[5], 0.);
  EXPECT_EQ((*balanced)[8], 4.);
  EXPECT_NEAR((*balanced)[2], 60., 1e-9);
  EXPECT_NEAR((*balanced)[11], 84., 1e-9);
  balanced = BalanceStopSupport(arms, target, {1., 1., .2, 1.}, {80., 40., 8., 90.}, 148.);
  ASSERT_TRUE(balanced);
  EXPECT_GE((*balanced)[5], 7.4 - 1e-8);
  EXPECT_LE((*balanced)[5], 40.);
  EXPECT_EQ((*balanced)[8], 4.);
  EXPECT_NEAR((*balanced)[2] + (*balanced)[5] + (*balanced)[8] + (*balanced)[11], 148., 1e-8);
  EXPECT_TRUE(LimitContactForceReference(*balanced, *balanced, {true,true,true,true},
                                        {80.,40.,8.,90.}, .5));
  balanced = BalanceStopSupport(arms, target, {1., 1., 1., 1.}, {100., 100., 100., 100.}, 148.);
  ASSERT_TRUE(balanced);
  for (int i = 0; i < 4; ++i) EXPECT_NEAR((*balanced)[3 * i + 2], 37., 1e-9);
  const auto slewed = SlewContactForceReference(target, *balanced, 1.);
  for (int i = 0; i < 12; ++i) EXPECT_LE(std::abs(slewed[i] - target[i]), 1. + 1e-10);
}

TEST(StopTransfer, WeakTripodRedistributesWithinCapsAndConservesNetForce) {
  ContactForces force{6., -3., 31., 1., 2., 56., 0., 0., 61., 0., 0., 0.};
  const auto target = UnloadWeakTripodFoot(force, 0, {90., 90., 90., 0.}, 148.);
  EXPECT_NEAR(target[2], 7.4, 1e-9);
  EXPECT_NEAR(target[5], 67.8, 1e-9);
  EXPECT_NEAR(target[8], 72.8, 1e-9);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(target[i] + target[i + 3] + target[i + 6],
                force[i] + force[i + 3] + force[i + 6], 1e-9);
    EXPECT_EQ(target[i + 9], 0.);
  }
  const auto limited = UnloadWeakTripodFoot(force, 0, {90., 58., 90., 0.}, 148.);
  EXPECT_EQ(limited[2], 27.);
  EXPECT_EQ(limited[5], 58.);
  EXPECT_EQ(limited[8], 63.);
}

TEST(StopTransfer, RearBiasedComPrioritizesMissingRearWithoutGrantingSupport) {
  auto feet = FeetOnPlane(0., 0.);
  feet.com_xy = std::array<double, 2>{-.12, .02};
  feet.height_m[3] += .032;
  StanceContactTransfer transfer;
  transfer.Start(6, std::nullopt, true);
  for (int i = 0; i < 40; ++i) transfer.Advance(feet, .004, true, true);
  const auto& out = transfer.output();
  ASSERT_EQ(out.priority_leg, 3u);
  ASSERT_EQ(out.contactMode(), 14u);
  ASSERT_TRUE(out.landing_vertical_reference[3]);
  EXPECT_NEAR(out.landing_vertical_reference[3]->first, feet.height_m[3] - .025, 1e-10);
  EXPECT_DOUBLE_EQ(out.landing_vertical_reference[3]->second, -.22);
  EXPECT_FALSE(out.complete);
  for (int i = 0; i < 10; ++i) {
    transfer.ObserveSolution(true, {0., 44., 48., 0.}, 148., .004);
    transfer.Advance(feet, .004, true, true);
  }
  EXPECT_DOUBLE_EQ(out.weak_tripod_s, .040);
  feet.height_m[3] -= .032;
  for (int i = 0; i < 20; ++i) {
    transfer.Advance(feet, .004, true, true);
    transfer.ObserveSolution(true, {0., 44., 48., 0.}, 148., .004);
  }
  EXPECT_EQ(out.contactMode(), 15u);
  EXPECT_FALSE(out.complete);
  for (int i = 0; i < 10; ++i) {
    transfer.ObserveSolution(true, {30., 51., 67., 0.}, 148., .004);
    transfer.Advance(feet, .004, true, true);
  }
  EXPECT_FALSE(out.complete);
  const std::array<double, 4> solved{12., 13., 63., 60.};
  transfer.ObserveSolution(true, solved, 148., .1);
  transfer.ObserveSolution(false, solved, 148., .004);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FALSE(out.complete);
    transfer.ObserveSolution(true, solved, 148., .1);
    transfer.Advance(feet, .004, true, true);
  }
  EXPECT_TRUE(out.complete);
  transfer.Start(9, std::nullopt, true);
  transfer.Advance(feet, .004, true, true);
  EXPECT_EQ(out.priority_leg, 2u);
  feet.com_xy = std::array<double, 2>{0., 0.};
  transfer.Advance(feet, .004, true, true);
  EXPECT_FALSE(out.priority_leg);
}

TEST(StanceForeAftHold, OnlyCommonDriftCanRequestBoundedBodyCorrection) {
  StanceForeAftHold hold;
  auto feet = FeetOnPlane(0., 0.);
  const double yaw = .5 * std::acos(-1.);
  hold.Capture(feet, 0., 0., yaw);
  auto observe = [&](int samples, double y, bool quiet = true) {
    for (int i = 0; i < samples; ++i) hold.Update(feet, 0., y, yaw, quiet, .004);
  };
  feet.horizontal_m[1][1] += .04;
  observe(100, 0.);  // One foot alone.
  observe(100, -.02);  // Odometry alone.
  EXPECT_DOUBLE_EQ(hold.acceleration(), 0.);
  for (int i : {0, 2, 3}) feet.horizontal_m[i][1] += .02;
  observe(1, -.02);
  EXPECT_NEAR(hold.acceleration(), .004, 1e-12);
  observe(90, -.02);
  EXPECT_NEAR(hold.acceleration(), .30, 1e-12);
  hold.Pause();
  observe(40, -.02);
  EXPECT_DOUBLE_EQ(hold.acceleration(), 0.);
  observe(20, -.02);
  EXPECT_GT(hold.acceleration(), 0.);
  observe(100, -.02, false);
  EXPECT_DOUBLE_EQ(hold.acceleration(), 0.);
  observe(1, -.06);
  observe(120, -.02);
  EXPECT_DOUBLE_EQ(hold.acceleration(), 0.);
}

TEST(StanceForeAftHold, DriftIsLimitedByThreeFeetInEitherDirection) {
  for (double sign : {1., -1.}) {
    StanceForeAftHold hold;
    auto feet = FeetOnPlane(0., 0.);
    hold.Capture(feet, 0., 0., 0.);
    auto observe = [&](double x) {
      for (int i = 0; i < 150; ++i) hold.Update(feet, x, 0., 0., true, .004);
    };
    feet.horizontal_m[0][0] += sign * .009;
    feet.horizontal_m[1][0] += sign * .035;
    observe(-sign * .032);
    EXPECT_DOUBLE_EQ(hold.acceleration(), 0.);
    feet.horizontal_m[2][0] += sign * .009;
    feet.horizontal_m[3][0] += sign * .010;
    observe(-sign * .032);
    EXPECT_NEAR(hold.acceleration(), sign * .09, 1e-12);
    observe(-sign * .007);
    EXPECT_NEAR(hold.acceleration(), sign * .03, 1e-12);
    observe(sign * .032);
    EXPECT_DOUBLE_EQ(hold.acceleration(), 0.);
  }
}

TEST(StanceGroundPlaneReference, NoisySpeedsSpendEvidenceAndCannotRefreshTheSlope) {
  auto feet = FeetOnPlane(.03, .05);
  StanceGroundPlaneReference ground;
  for (int i = 0; i < 100; ++i) {
    feet.velocity_mps[1] = i % 5 == 0 ? .11 : 0.;
    ground.Observe(feet, .004, true);
  }
  ASSERT_TRUE(ground.slope());
  const auto saved = *ground.slope();
  feet.velocity_mps[1] = .11;
  ground.Observe(feet, .004, true);
  EXPECT_FALSE(ground.slope());
  EXPECT_TRUE(ground.consistentWith(saved));
  feet.velocity_mps[1] = .18;
  ground.Observe(feet, .004, true);
  EXPECT_FALSE(ground.consistentWith(saved));
  feet.velocity_mps[1] = .11;
  ObserveQuietStance(ground, feet);
  EXPECT_FALSE(ground.slope());
}

TEST(StanceContactTransfer, ModerateSlopeNeedsBothReturningFeetAndRejectsLateralFlyby) {
  // FR and RL agree after projection. RR is 18 mm above RL in world z,
  // but only 2 mm off the witnessed support plane.
  const GroundSlope slope{0., -.053};
  auto feet = FeetOnPlane(slope[0], slope[1]);
  feet.height_m[2] += .002;
  feet.height_m[1] += .012;
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode, slope);
  const auto advance = [&] {
    for (int i = 0; i < 16; ++i) transfer.Advance(feet, .004);
  };
  feet.height_m[1] += .03;
  advance();
  EXPECT_EQ(transfer.output().load_fraction[2], 0.);
  feet.height_m[1] -= .03;
  feet.horizontal_velocity_mps[2][0] = .20;
  advance();
  EXPECT_EQ(transfer.output().load_fraction[2], 0.);
  feet.horizontal_velocity_mps[2][0] = 0.;
  feet.horizontal_velocity_mps[1][0] = .3;
  advance();
  EXPECT_EQ(transfer.output().load_fraction[2], 0.);
  feet.horizontal_velocity_mps[1][0] = 0.;
  advance();
  EXPECT_TRUE(transfer.output().complete);
  transfer.Start(kTrotFrRlMode);
  advance();
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[2], 0.);
}

TEST(StanceGroundPlaneReference, RequiresSustainedQuietFourFootAgreement) {
  const auto feet = FeetOnPlane(.065, -.035);
  StanceGroundPlaneReference ground;
  // A scheduling gap still contributes only one independent sample.
  ground.Observe(feet, 1.0, true);
  EXPECT_FALSE(ground.slope());
  for (int i = 0; i < 100; ++i) ground.Observe(feet, .004, false);
  EXPECT_FALSE(ground.slope());

  auto warped = feet;
  warped.height_m[1] += .065;
  ObserveQuietStance(ground, warped);
  EXPECT_FALSE(ground.slope());
  auto degenerate = feet;
  for (auto& xy : degenerate.horizontal_m) xy[1] = 0.0;
  ObserveQuietStance(ground, degenerate);
  EXPECT_FALSE(ground.slope());
  auto moving = feet;
  moving.velocity_mps[2] = .55;
  ObserveQuietStance(ground, moving);
  EXPECT_FALSE(ground.slope());

  ObserveQuietStance(ground, feet);
  ASSERT_TRUE(ground.slope());
  EXPECT_NEAR((*ground.slope())[0], .065, 1e-8);
  EXPECT_NEAR((*ground.slope())[1], -.035, 1e-8);
  ground.Reset();
  EXPECT_FALSE(ground.slope());
  ObserveQuietStance(ground, FeetOnPlane(-.035, .045));
  ASSERT_TRUE(ground.slope());
  EXPECT_NEAR((*ground.slope())[0], -.035, 1e-8);
  EXPECT_NEAR((*ground.slope())[1], .045, 1e-8);
}

TEST(StanceContactTransfer, LearnedSlopeAdmitsLandingOverTheHighDiagonalThroughTheLoadRamp) {
  auto feet = FeetOnPlane(.065, -.035);
  ASSERT_GT(feet.height_m[0] - feet.height_m[3], .030);
  StanceGroundPlaneReference ground;
  ObserveQuietStance(ground, feet);
  ASSERT_TRUE(ground.slope());
  // The robot has changed height since acquisition; only the slope transfers.
  for (double& z : feet.height_m) z += .022;
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode, ground.slope());
  transfer.Advance(feet, .004);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  for (int i = 0; i < 100 && transfer.output().load_fraction[1] == 0.0; ++i) {
    transfer.Advance(feet, .004);
  }
  EXPECT_GT(transfer.output().load_fraction[1], 0.0);
  EXPECT_LT(transfer.output().load_fraction[1], 1.0);
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004);
  EXPECT_TRUE(transfer.output().complete);
  // Starting a fresh transfer without a qualified reference uses the flat rule.
  transfer.Start(kTrotFrRlMode);
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
}

TEST(StanceContactTransfer, AStoredSlopeCannotAdmitALiftedOrMovingFoot) {
  auto feet = FeetOnPlane(.065, -.035);
  StanceGroundPlaneReference ground;
  ObserveQuietStance(ground, feet);
  ASSERT_TRUE(ground.slope());
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode, ground.slope());
  feet.height_m[1] += .07;
  feet.velocity_mps[2] = .60;
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  EXPECT_EQ(transfer.output().wbcContactMode(), kTrotFrRlMode);
  EXPECT_FALSE(transfer.output().complete);
  feet.velocity_mps[2] = 0.0;
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004, true);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[1], 0.0);
  EXPECT_DOUBLE_EQ(transfer.output().probe_fraction[1], 0.0);
  EXPECT_FALSE(transfer.output().complete);
}

TEST(StanceContactTransfer, HighSideFootNeedsCorroborationBeforeJoiningTheOldDiagonal) {
  auto feet = FeetOnPlane(.065, -.035);
  ASSERT_GT(feet.height_m[1] - feet.height_m[3], .015);
  StanceGroundPlaneReference ground;
  ObserveQuietStance(ground, feet);
  ASSERT_TRUE(ground.slope());
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode, ground.slope());
  // FL is on the remembered plane but the only other incoming foot is airborne.
  feet.height_m[2] += .06;
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  EXPECT_EQ(transfer.output().wbcContactMode(), 13u);
  EXPECT_DOUBLE_EQ(transfer.output().probe_fraction[1], .05);
  EXPECT_FALSE(transfer.output().complete);
}

TEST(StanceContactTransfer, DiagonalProbeAdmitsOneRespondingFootDespiteTheOldHeightMismatch) {
  auto feet = FeetOnPlane(0., 0.);
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode);
  feet.height_m[0] += .034;  // The old diagonal misses the usual 30 mm check.
  feet.height_m[1] += .010;
  feet.height_m[2] += .035;
  for (int i = 0; i < 18; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().wbcContactMode(), kTrotFrRlMode);
  for (int i = 0; i < 15; ++i) transfer.Advance(feet, .004, true);
  ASSERT_DOUBLE_EQ(transfer.output().probe_fraction[1], .05);
  EXPECT_DOUBLE_EQ(transfer.output().probe_fraction[2], 0.0);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  ASSERT_TRUE(transfer.output().landing_vertical_reference[1]);
  EXPECT_NEAR(transfer.output().landing_vertical_reference[1]->first, -.325, 1e-12);

  feet.height_m[1] -= .006;
  for (int i = 0; i < 4; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  for (int i = 0; i < 16; ++i) transfer.Advance(feet, .004, true);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[1], 1.);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[2], 0.);
  EXPECT_FALSE(transfer.output().complete);
  feet.height_m[1] += .04;
  for (int i = 0; i < 9; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
}

TEST(StanceContactTransfer, UnresponsiveProbeRotatesWhileKeepingAOneFootBudget) {
  auto feet = FeetOnPlane(0., 0.);
  feet.height_m[0] += .034;
  feet.height_m[1] += .005;
  feet.height_m[2] += .006;
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode);
  bool saw_first = false, saw_second = false;
  for (int i = 0; i < 175; ++i) {
    transfer.Advance(feet, .004, true);
    const auto& probe = transfer.output().probe_fraction;
    EXPECT_LE(probe[1] + probe[2], .05);
    saw_first |= probe[1] > 0.;
    saw_second |= probe[2] > 0.;
    EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  }
  EXPECT_TRUE(saw_first && saw_second);
  EXPECT_FALSE(transfer.output().complete);
}

TEST(StanceContactTransfer, ASecondRespondingFootCanCompleteTheIndependentTransfer) {
  auto feet = FeetOnPlane(0., 0.);
  feet.height_m[0] += .034;
  feet.height_m[1] += .010;
  feet.height_m[2] += .011;
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode);
  for (int i = 0; i < 40; ++i) transfer.Advance(feet, .004, true);
  ASSERT_DOUBLE_EQ(transfer.output().probe_fraction[1], .05);
  feet.height_m[1] -= .006;
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004, true);
  ASSERT_DOUBLE_EQ(transfer.output().load_fraction[1], 1.);
  ASSERT_DOUBLE_EQ(transfer.output().probe_fraction[2], .05);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[2], 0.);
  feet.height_m[2] -= .007;
  for (int i = 0; i < 20; ++i) transfer.Advance(feet, .004, true);
  EXPECT_TRUE(transfer.output().complete);
  EXPECT_EQ(transfer.output().contactMode(), kStanceMode);
}

TEST(StanceContactTransfer, DiagonalProbeRequiresAnIndependentQuietSupportEstimate) {
  auto feet = FeetOnPlane(0., 0.);
  feet.height_m[0] += .040;
  feet.height_m[1] += .008;
  feet.height_m[2] += .012;
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode, GroundSlope{.02, .05});
  // This saved slope disagrees with the two current supports.
  for (int i = 0; i < 100; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().wbcContactMode(), kTrotFrRlMode);
  transfer.Start(kTrotFrRlMode);
  feet.horizontal_velocity_mps[3][0] = .15;
  for (int i = 0; i < 100; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().wbcContactMode(), kTrotFrRlMode);
  feet.horizontal_velocity_mps[3][0] = 0.;
  for (int i = 0; i < 100; ++i) transfer.Advance(feet, .004, false);
  EXPECT_EQ(transfer.output().wbcContactMode(), kTrotFrRlMode);
}

TEST(StanceGroundPlaneReference, RejectsSteepUnstableAndLostEvidence) {
  StanceGroundPlaneReference ground;
  ObserveQuietStance(ground, FeetOnPlane(.13, .10));
  EXPECT_FALSE(ground.slope());
  for (int i = 0; i < 100; ++i) {
    ground.Observe(FeetOnPlane(i % 2 ? .06 : -.06, .0), .004, true);
  }
  EXPECT_FALSE(ground.slope());
  auto feet = FeetOnPlane(.04, -.06);
  ObserveQuietStance(ground, feet);
  ASSERT_TRUE(ground.slope());
  ground.Observe(feet, .004, false);
  EXPECT_FALSE(ground.slope());
  for (int i = 0; i < 40; ++i) ground.Observe(feet, .004, true);
  EXPECT_FALSE(ground.slope());
  feet.horizontal_velocity_mps[0][0] = std::numeric_limits<double>::quiet_NaN();
  ObserveQuietStance(ground, feet);
  EXPECT_FALSE(ground.slope());
}

TEST(StanceContactTransfer, SlopedLandingTracksOnlyDownAndPairedEvidenceCanBeLost) {
  auto feet = FeetOnPlane(.065, -.035);
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode, GroundSlope{.065, -.035});
  const double fl_floor = feet.height_m[1], rr_floor = feet.height_m[2];
  feet.height_m[1] += .020;
  feet.height_m[2] -= .009;
  transfer.Advance(feet, .004);
  ASSERT_TRUE(transfer.output().landing_vertical_reference[1]);
  ASSERT_TRUE(transfer.output().landing_vertical_reference[2]);
  EXPECT_NEAR(transfer.output().landing_vertical_reference[1]->first, fl_floor, 1e-10);
  EXPECT_DOUBLE_EQ(transfer.output().landing_vertical_reference[2]->first, feet.height_m[2]);

  feet.height_m[1] = fl_floor;
  feet.height_m[2] = rr_floor;
  for (int i = 0; i < 4; ++i) transfer.Advance(feet, .004);
  ASSERT_GT(transfer.output().load_fraction[1], .0);
  feet.velocity_mps[2] = .25;
  for (int i = 0; i < 5; ++i) transfer.Advance(feet, .004);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  EXPECT_EQ(transfer.output().wbcContactMode(), kTrotFrRlMode);
}

TEST(StanceContactTransfer, MovingFootKeepsOldDiagonalAndThenAdmitsEachFootGradually) {
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode);
  FootVerticalKinematics feet;
  feet.valid = true;
  feet.height_m = {-.31, -.30, -.30, -.31};
  feet.velocity_mps = {0., .9, .0, 0.};
  transfer.Advance(feet, .004);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  transfer.Advance(feet, .004);
  EXPECT_EQ(transfer.output().load_fraction, (std::array<double, 4>{1., 0., .125, 1.}));
  EXPECT_FALSE(transfer.output().complete);

  feet.velocity_mps[1] = 0.;
  for (int i = 0; i < 10; ++i) transfer.Advance(feet, .004);
  EXPECT_TRUE(transfer.output().complete);
  EXPECT_EQ(transfer.output().contactMode(), kStanceMode);
}

TEST(StanceContactTransfer, SeparatingFootUnloadsAndCanLandAfterLongWait) {
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode);
  FootVerticalKinematics feet;
  feet.valid = true;
  transfer.Advance(feet, .032);
  EXPECT_EQ(transfer.output().contactMode(), kTrotFrRlMode);
  transfer.Advance(feet, .004);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[1], .125);
  feet.height_m[1] = .03;
  transfer.Advance(feet, .008);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[1], 0.);
  for (int i = 0; i < 250; ++i) transfer.Advance(feet, .004);
  EXPECT_TRUE(transfer.output().active);
  EXPECT_FALSE(transfer.output().complete);
  EXPECT_EQ(transfer.output().load_fraction, (std::array<double, 4>{1., 0., 1., 1.}));
  ASSERT_TRUE(transfer.output().landing_vertical_reference[1]);
  EXPECT_LT(transfer.output().landing_vertical_reference[1]->first, feet.height_m[1]);

  feet.height_m[1] = 0.;
  transfer.Advance(feet, .004);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[1], 0.);
  transfer.Advance(feet, .004);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[1], .125);
  for (int i = 0; i < 7; ++i) transfer.Advance(feet, .004);
  EXPECT_TRUE(transfer.output().complete);
  EXPECT_EQ(transfer.output().contactMode(), kStanceMode);
  EXPECT_FALSE(transfer.output().landing_vertical_reference[1]);
}

TEST(StanceContactTransfer, LandingHoldsTheLowFootAndLowersTheOtherBeforeAddingLoad) {
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode);
  FootVerticalKinematics feet;
  feet.valid = true;
  // First handover sample in the failed run, relative to the lower old support.
  feet.height_m = {-.30606, -.33064, -.31543, -.33000};
  feet.velocity_mps = {0., -.222, -.181, 0.};
  transfer.Advance(feet, .004);
  const auto& output = transfer.output();
  EXPECT_FALSE(output.landing_vertical_reference[0]);
  EXPECT_FALSE(output.landing_vertical_reference[3]);
  ASSERT_TRUE(output.landing_vertical_reference[1]);
  ASSERT_TRUE(output.landing_vertical_reference[2]);
  EXPECT_DOUBLE_EQ(output.landing_vertical_reference[1]->first, feet.height_m[1]);
  EXPECT_DOUBLE_EQ(output.landing_vertical_reference[1]->second, 0.);
  EXPECT_NEAR(output.landing_vertical_reference[2]->first, feet.height_m[3], 1e-12);
  EXPECT_LT(output.landing_vertical_reference[2]->second, 0.);
  EXPECT_EQ(output.contactMode(), kTrotFrRlMode);

  // The motion target continues after a missed geometric gate, without load.
  feet.height_m[1] += .090;
  feet.velocity_mps[1] = .303;
  transfer.Advance(feet, .004);
  ASSERT_TRUE(output.landing_vertical_reference[1]);
  EXPECT_NEAR(output.landing_vertical_reference[1]->first, feet.height_m[1] - .025, 1e-12);
  EXPECT_DOUBLE_EQ(output.landing_vertical_reference[1]->second, -.22);
  EXPECT_DOUBLE_EQ(output.load_fraction[1], 0.);
  feet.height_m[1] = std::numeric_limits<double>::quiet_NaN();
  transfer.Advance(feet, .004);
  EXPECT_FALSE(output.landing_vertical_reference[1]);
  EXPECT_FALSE(output.landing_vertical_reference[2]);
}

TEST(StanceContactTransfer, StablePlaneAllowsOnlySoftProbeUntilFootApproaches) {
  StanceContactTransfer transfer;
  transfer.Start(kTrotFlRrMode);
  FootVerticalKinematics feet;
  feet.valid = feet.horizontal_valid = true;
  feet.horizontal_m = {{{0.20, -0.15}, {0.20, 0.15}, {-0.20, -0.15}, {-0.20, 0.15}}};
  // Original FL/RR rule rejects FR at 20 mm. The three-foot estimate
  // puts FR 10 mm from the plane, close enough for a probe only.
  feet.height_m = {0.020, 0.010, 0.0, 0.0};
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004, true);
  EXPECT_FALSE(transfer.output().complete);
  EXPECT_EQ(transfer.output().contactMode(), 7u);
  EXPECT_EQ(transfer.output().wbcContactMode(), kStanceMode);
  EXPECT_DOUBLE_EQ(transfer.output().probe_fraction[0], .05);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[0], 0.);

  for (int i = 0; i < 9; ++i) transfer.Advance(feet, .004, false);
  EXPECT_EQ(transfer.output().wbcContactMode(), transfer.output().contactMode());
  EXPECT_FALSE(transfer.output().complete);

  // FR remains above the old 15 mm gate but closes to 6 mm of the plane.
  feet.height_m[0] = .016;
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004, true);
  EXPECT_TRUE(transfer.output().complete);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[0], 1.);
}

TEST(StanceContactTransfer, EstablishedTripodContinuesProbeWithoutOldDiagonalAgreement) {
  StanceContactTransfer transfer;
  transfer.Start(kTrotFlRrMode);
  auto feet = FeetOnPlane(0., 0.);
  // The settled FL/RR/RL plane has 22 mm elevation at FR. A 12 mm gap
  // allows a probe, while the old diagonal rule rejects FR.
  feet.height_m = {.034, .028, 0., .006};
  for (int i = 0; i < 60; ++i) transfer.Advance(feet, .004, true);
  ASSERT_EQ(transfer.output().contactMode(), 7u);
  ASSERT_DOUBLE_EQ(transfer.output().probe_fraction[0], .05);

  // The same three supports tilt slightly. The original two now differ
  // by 34 mm, while the three-foot slope and FR's gap stay consistent.
  feet.height_m[0] += .006;
  feet.height_m[1] += .006;
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().contactMode(), 7u);
  EXPECT_DOUBLE_EQ(transfer.output().probe_fraction[0], .05);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[0], 0.);
  EXPECT_FALSE(transfer.output().complete);

  feet.height_m[0] -= .006;
  for (int i = 0; i < 12; ++i) transfer.Advance(feet, .004, true);
  EXPECT_TRUE(transfer.output().complete);
}

TEST(StanceContactTransfer, TripodVelocityNoiseSpendsEvidenceWithoutBypassingFootGates) {
  StanceContactTransfer transfer;
  transfer.Start(kTrotFlRrMode);
  auto feet = FeetOnPlane(0., 0.);
  feet.height_m = {.023, .010, 0., 0.};
  for (int i = 0; i < 60; ++i) transfer.Advance(feet, .004, true);
  ASSERT_DOUBLE_EQ(transfer.output().probe_fraction[0], .05);

  feet.velocity_mps[1] = .10;  // One rejected 80 mm/s support spread sample.
  transfer.Advance(feet, .004, true);
  EXPECT_LT(transfer.output().probe_fraction[0], .05);
  feet.velocity_mps[1] = 0.0;
  transfer.Advance(feet, .004, true);
  EXPECT_DOUBLE_EQ(transfer.output().probe_fraction[0], .05);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[0], 0.);

  // A moving or high foot must unload even if the three support feet
  // continue to corroborate their own plane.
  feet.velocity_mps[0] = .08;
  for (int i = 0; i < 10; ++i) transfer.Advance(feet, .004, true);
  EXPECT_DOUBLE_EQ(transfer.output().probe_fraction[0], 0.);
  feet.velocity_mps[0] = 0.0;
  feet.height_m[0] = .027;  // 17 mm above plane, outside 15 mm soft gate.
  for (int i = 0; i < 50; ++i) transfer.Advance(feet, .004, true);
  EXPECT_EQ(transfer.output().wbcContactMode(), 7u);
  EXPECT_DOUBLE_EQ(transfer.output().load_fraction[0], 0.);
  EXPECT_FALSE(transfer.output().complete);
}

TEST(ContactForceRamp, ExistingStandIsNotUnloadedAtFirstWbcHandoff) {
  ContactForceRamp ramp;
  for (double bound : ramp.Update(ContactFlags(15), .004, .1, 150.)) EXPECT_TRUE(std::isinf(bound));
}
TEST(ContactForceRamp, NewContactLoadsGraduallyWhileOldSupportsRemainAvailable) {
  ContactForceRamp ramp;
  ramp.Update(ContactFlags(15), .004, .1, 150.);
  ramp.Update(ContactFlags(9), .004, .1, 150.);
  auto bounds = ramp.Update(ContactFlags(15), .004, .1, 150.);
  EXPECT_TRUE(std::isinf(bounds[0])); EXPECT_TRUE(std::isinf(bounds[3]));
  EXPECT_DOUBLE_EQ(bounds[1], 0.); EXPECT_DOUBLE_EQ(bounds[2], 0.);
  for (int i = 1; i <= 12; ++i) {
    bounds = ramp.Update(ContactFlags(15), .004, .1, 150.);
    EXPECT_NEAR(bounds[1], 6. * i, 1e-10);
    EXPECT_NEAR(bounds[2], 6. * i, 1e-10);
  }
  // Load transfer can finish on the new diagonal without resetting its age.
  bounds = ramp.Update(ContactFlags(6), .004, .1, 150.);
  EXPECT_NEAR(bounds[1], 78., 1e-10); EXPECT_DOUBLE_EQ(bounds[0], 0.);
  for (int i = 0; i < 20; ++i) bounds = ramp.Update(ContactFlags(6), .004, .1, 150.);
  EXPECT_TRUE(std::isinf(bounds[1]));
}
TEST(ContactForceRamp, LiftoffAndEpochResetCannotReuseContactAge) {
  ContactForceRamp ramp;
  ramp.Update(ContactFlags(15), .004, .1, 150.);
  ramp.Update(ContactFlags(9), .004, .1, 150.);
  ramp.Update(ContactFlags(15), .004, .1, 150.);
  ramp.Update(ContactFlags(15), .004, .1, 150.);
  ramp.Update(ContactFlags(9), .004, .1, 150.);
  EXPECT_DOUBLE_EQ(ramp.Update(ContactFlags(15), .004, .1, 150.)[1], 0.);
  ramp.Reset();
  EXPECT_TRUE(std::isinf(ramp.Update(ContactFlags(15), .004, .1, 150.)[1]));
}
TEST(ContactForceRamp, DisabledRampPreservesImmediateForceAvailability) {
  ContactForceRamp ramp;
  ramp.Update(ContactFlags(9), .004, 0., 150.);
  for (double bound : ramp.Update(ContactFlags(15), .004, 0., 150.)) EXPECT_TRUE(std::isinf(bound));
}
TEST(ContactForceRamp, InvalidParametersAreRejected) {
  ContactForceRamp ramp;
  EXPECT_THROW(ramp.Update(ContactFlags(15), 0., .1, 150.), std::invalid_argument);
  EXPECT_THROW(ramp.Update(ContactFlags(15), .004, -.1, 150.), std::invalid_argument);
  EXPECT_THROW(ramp.Update(ContactFlags(15), .004, .1, 0.), std::invalid_argument);
  EXPECT_THROW(ramp.Update(ContactFlags(15), .004, .1,
                          std::numeric_limits<double>::infinity()), std::invalid_argument);
}

TEST(ContactForceReference, BoundsAWholeFeedbackCorrectionAlongOneDirection) {
  const double inf = std::numeric_limits<double>::infinity();
  const std::array<double, kLegCount> bounds{inf, 0.0, 0.0, inf};
  const std::array<double, 3 * kLegCount> nominal{0., 0., 75., 0., 0., 0., 0., 0., 0., 0., 0., 75.};
  const std::array<double, 3 * kLegCount> evaluated{0., 0., -200., 70., 60., 40., 0., 0., 0., 0., 0., 300.};
  const auto limited = LimitContactForceReference(evaluated, nominal, ContactFlags(9), bounds, 0.5);
  ASSERT_TRUE(limited);
  EXPECT_DOUBLE_EQ(limited->feedback_scale, 75. / 275.);
  EXPECT_NEAR(limited->force[2], 0., 1e-12);
  EXPECT_DOUBLE_EQ(limited->force[11], 75. + 225. * limited->feedback_scale);
  for (std::size_t i = 3; i < 9; ++i) EXPECT_DOUBLE_EQ(limited->force[i], 0.);
}

TEST(ContactForceReference, RespectsFrictionAndTouchdownBoundsAndPassesFeasibleInput) {
  const auto support = ContactFlags(15);
  const std::array<double, kLegCount> cap{100., 30., 30., 100.};
  const std::array<double, 3 * kLegCount> nominal{0., 0., 40., 0., 0., 25., 0., 0., 25., 0., 0., 40.};
  auto candidate = nominal;
  candidate[0] = 40.;
  candidate[5] = 45.;
  const auto limited = LimitContactForceReference(candidate, nominal, support, cap, 0.5);
  ASSERT_TRUE(limited);
  EXPECT_DOUBLE_EQ(limited->feedback_scale, 0.25);
  EXPECT_DOUBLE_EQ(limited->force[0], 10.);
  EXPECT_DOUBLE_EQ(limited->force[5], 30.);
  candidate[5] = 28.;
  const auto cone_bound = LimitContactForceReference(candidate, nominal, support, cap, 0.5);
  ASSERT_TRUE(cone_bound);
  EXPECT_DOUBLE_EQ(cone_bound->feedback_scale, 0.5);
  EXPECT_DOUBLE_EQ(cone_bound->force[0], 20.);
  candidate[0] = 14.;
  const auto feasible = LimitContactForceReference(candidate, nominal, support, cap, 0.5);
  ASSERT_TRUE(feasible);
  EXPECT_DOUBLE_EQ(feasible->feedback_scale, 1.0);
  EXPECT_EQ(feasible->force, candidate);
  candidate[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(LimitContactForceReference(candidate, nominal, support, cap, 0.5));
}

TEST(ContactForceReference, TotalVerticalFeedbackLimitPreservesDirection) {
  const auto support = ContactFlags(9);
  const double inf = std::numeric_limits<double>::infinity();
  const std::array<double, kLegCount> cap{inf, 0., 0., inf};
  const std::array<double, 3 * kLegCount> nominal{0., 0., 75., 0., 0., 0., 0., 0., 0., 0., 0., 75.};
  auto feedback = nominal;
  feedback[2] = -75.;
  feedback[9] = 6.;
  feedback[11] = 15.;

  const auto unilateral = LimitContactForceReference(feedback, nominal, support, cap, .5);
  ASSERT_TRUE(unilateral);
  EXPECT_DOUBLE_EQ(unilateral->force[2] + unilateral->force[11], 45.);
  const auto downward = LimitContactForceReference(feedback, nominal, support, cap, .5, 30.);
  ASSERT_TRUE(downward);
  EXPECT_DOUBLE_EQ(downward->feedback_scale, 1. / 7.);
  EXPECT_NEAR(downward->force[2] + downward->force[11], 120., 1e-12);
  EXPECT_NEAR(downward->force[9], 6. / 7., 1e-12);

  feedback[2] = 175.;
  feedback[11] = 125.;
  const auto upward = LimitContactForceReference(feedback, nominal, support, cap, .5, 30.);
  ASSERT_TRUE(upward);
  EXPECT_DOUBLE_EQ(upward->feedback_scale, .2);
  EXPECT_DOUBLE_EQ(upward->force[2] + upward->force[11], 180.);
}

TEST(ContactForceReference, ZeroVerticalBudgetAllowsNetNeutralRedistribution) {
  const auto support = ContactFlags(9);
  const std::array<double, kLegCount> cap{100., 0., 0., 100.};
  const std::array<double, 3 * kLegCount> nominal{0., 0., 50., 0., 0., 0., 0., 0., 0., 0., 0., 50.};
  auto feedback = nominal;
  feedback[2] = 60.;
  feedback[11] = 40.;
  const auto limited = LimitContactForceReference(feedback, nominal, support, cap, .5, 0.);
  ASSERT_TRUE(limited);
  EXPECT_DOUBLE_EQ(limited->feedback_scale, 1.);
  EXPECT_EQ(limited->force, feedback);
  EXPECT_FALSE(LimitContactForceReference(feedback, nominal, support, cap, .5, -1.));
  EXPECT_FALSE(LimitContactForceReference(
      feedback, nominal, support, cap, .5, std::numeric_limits<double>::quiet_NaN()));
}

TEST(StanceLoadBalance, RedistributesTheBodyWeightAndKeepsMissingFootUnloaded) {
  const StanceFeet feet{{{.20, -.15, .025}, {.20, .15, .001},
                         {-.20, -.15, .008}, {-.20, .15, 0.}}};
  const std::array<double, kLegCount> bounds{0., 100., 100., 100.};
  const std::array<double, 2> com{-.02, .035};
  const auto force = BalanceStanceTripod(feet, ContactFlags(7), bounds, com, 150., 0.);
  ASSERT_TRUE(force);
  EXPECT_DOUBLE_EQ((*force)[2], 0.);
  EXPECT_NEAR((*force)[5], 67.5, 1e-12);
  EXPECT_NEAR((*force)[8], 57.5, 1e-12);
  EXPECT_NEAR((*force)[11], 25.0, 1e-12);
}

TEST(StanceLoadBalance, SmallProbePreservesVerticalEquilibriumAndRespectsCaps) {
  const StanceFeet feet{{{.20, -.15, .025}, {.20, .15, .001},
                         {-.20, -.15, .008}, {-.20, .15, 0.}}};
  const std::array<double, kLegCount> bounds{6., 100., 100., 100.};
  const std::array<double, 2> com{-.02, .035};
  const auto force = BalanceStanceTripod(feet, ContactFlags(7), bounds, com, 150., 5.);
  ASSERT_TRUE(force);
  EXPECT_DOUBLE_EQ((*force)[2], 5.);
  double total = 0.0, x_moment = 0.0, y_moment = 0.0;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const double fz = (*force)[3 * leg + 2];
    EXPECT_GE(fz, 0.0);
    EXPECT_LE(fz, bounds[leg]);
    total += fz;
    x_moment += fz * feet[leg][0];
    y_moment += fz * feet[leg][1];
  }
  EXPECT_NEAR(total, 150., 1e-12);
  EXPECT_NEAR(x_moment, 150. * com[0], 1e-12);
  EXPECT_NEAR(y_moment, 150. * com[1], 1e-12);
  EXPECT_FALSE(BalanceStanceTripod(feet, ContactFlags(7), bounds, com, 150., 7.));
}

TEST(StanceLoadBalance, RejectsUnsafeSupportGeometryAndUnavailableForce) {
  StanceFeet feet{{{.20, -.15, .025}, {.20, .15, .001},
                   {-.20, -.15, .008}, {-.20, .15, 0.}}};
  const std::array<double, kLegCount> bounds{0., 100., 100., 100.};
  const std::array<double, 2> com{-.02, .035};
  EXPECT_FALSE(BalanceStanceTripod(feet, ContactFlags(6), bounds, com, 150., 0.));
  EXPECT_FALSE(BalanceStanceTripod(feet, ContactFlags(7), bounds, {.14, -.14}, 150., 0.));
  EXPECT_FALSE(BalanceStanceTripod(feet, ContactFlags(7), {0., 60., 100., 100.}, com, 150., 0.));
  feet[3][2] = .18;
  EXPECT_FALSE(BalanceStanceTripod(feet, ContactFlags(7), bounds, com, 150., 0.));
  feet[3] = {0., 0., 0.};
  EXPECT_FALSE(BalanceStanceTripod(feet, ContactFlags(7), bounds, com, 150., 0.));
}

TEST(StanceLoadBalance, SlewsTheFeasibleForceVectorTogether) {
  ContactForces previous{}, target{};
  previous[5] = 15.0;
  previous[8] = 65.0;
  previous[11] = 70.0;
  target[3] = 20.0;
  target[5] = 70.0;
  target[8] = 50.0;
  target[11] = 30.0;
  const auto next = SlewContactForceReference(previous, target, 1.0);
  EXPECT_NEAR(next[3], target[3] / 55.0, 1e-12);
  EXPECT_NEAR(next[5], 16.0, 1e-12);
  EXPECT_NEAR(next[5] + next[8] + next[11], 150.0, 1e-12);
  EXPECT_EQ(SlewContactForceReference(next, target, 60.0), target);
}

}  // namespace custom_dog_control

#include "custom_dog_control/control/TrotLoadTransfer.hpp"
#include "custom_dog_control/control/ReverseMotionGuard.hpp"

namespace custom_dog_control {
TEST(TrotAllocation, MissingLoadFollowsBothSupportDiagonals) {
  const StanceFeet feet{{{.20,-.15,0}, {.20,.15,0}, {-.20,-.15,0}, {-.20,.15,0}}};
  for (unsigned next : {6u,9u}) {
    ContactForces last{}, raw{}, clipped{};
    std::array<double,4> bounds{};
    for (int i=0; i<4; ++i) {
      const bool joining = next & (8u>>i);
      raw[3*i+2] = 37.;
      last[3*i+2] = joining ? 0. : 74.;
      clipped[3*i+2] = joining ? 0. : 37.;
      bounds[i] = joining ? 0. : INFINITY;
    }
    const auto out = RedistributeTrotLoad(clipped, raw, last, feet, bounds, next, 148., 30.);
    ASSERT_TRUE(out);
    EXPECT_EQ(out->force, last);
    EXPECT_EQ(out->missing_n, 0.);
    for (int i=0; i<4; ++i) if (bounds[i]>0.) bounds[i] = 40.;
    const auto capped = RedistributeTrotLoad(clipped, raw, last, feet, bounds, next, 148., 30.);
    ASSERT_TRUE(capped);
    EXPECT_EQ(capped->missing_n,68.);
    for (int i=0; i<4; ++i) EXPECT_LE(capped->force[3*i+2],bounds[i]);
    EXPECT_FALSE(RedistributeTrotLoad(clipped,raw,last,feet,bounds,15,148.,30.));
    raw[3] = NAN;
    EXPECT_FALSE(RedistributeTrotLoad(clipped,raw,last,feet,bounds,next,148.,30.));
  }
}

TEST(TrotAllocation, AbnormalPolicyCannotDemandUnlimitedSupport) {
  ContactForces nominal{}, previous{}, clipped{};
  nominal[2]=-121.28; nominal[5]=27.72; nominal[8]=28.55; nominal[11]=366.49;
  clipped[5]=27.72; clipped[8]=28.55;
  previous[5]=77.28; previous[8]=81.04;
  const auto out=RedistributeTrotLoad(clipped,nominal,previous,{}, {0.,INFINITY,INFINITY,0.},9,148.62,30.30);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->force[5]+out->force[8],178.92,1e-8);
  EXPECT_EQ(out->force[2]+out->force[11],0.);
}

TEST(ReverseRearm, NeutralMustFollowPhysicalRecoveryAndBeFresh) {
  ReverseMotionGuard guard;
  guard.ObserveStance(.34,.2,true,.004);
  for (int i=0;i<20;++i) guard.Update(.326,true,-.05,-.05,.2,.004);
  ASSERT_TRUE(guard.braking());
  guard.RequireNeutral();
  guard.FinishStop();
  for (int i=0;i<100;++i) {
    guard.ObserveStance(.332,.2,true,.004);
    EXPECT_FALSE(guard.ObserveNeutral(i*.004,true,0.));
  }
  EXPECT_TRUE(guard.reverseInhibited());
  EXPECT_TRUE(guard.AllowsOtherMotion());
  EXPECT_NEAR(*guard.recoveryThreshold(),.335,1e-9);
  guard.ObserveStance(.34,.91,true,.004);
  EXPECT_TRUE(guard.reverseInhibited());
  guard.ObserveStance(.34,.3,true,.004);
  ASSERT_TRUE(guard.waitingNeutral());
  for (int i=0;i<40;++i) EXPECT_FALSE(guard.ObserveNeutral(1.,true,0.));
  EXPECT_FALSE(guard.ObserveNeutral(1.12,false,0.));
  EXPECT_FALSE(guard.ObserveNeutral(1.2,true,-.1));
  for (int i=0;i<25;++i) EXPECT_FALSE(guard.ObserveNeutral(2.+i*.004,true,0.));
  EXPECT_TRUE(guard.ObserveNeutral(2.1,true,0.));
  EXPECT_FALSE(guard.reverseBlocked());
}
}  // namespace custom_dog_control
