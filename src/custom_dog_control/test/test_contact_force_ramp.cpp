#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "custom_dog_control/control/ContactForceRamp.hpp"
#include "custom_dog_control/control/ContactForceReference.hpp"
#include "custom_dog_control/control/StanceContactTransfer.hpp"
#include "custom_dog_control/control/StanceForeAftHold.hpp"
#include "custom_dog_control/control/StanceHeightRecovery.hpp"
#include "custom_dog_control/control/StanceSupportGuard.hpp"
#include "custom_dog_control/control/LocalSupportPlane.hpp"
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

TEST(LocalSupportPlane, AlternatingLoadedPairsCancelBaseHeightDriftAndExpire) {
  LocalSupportPlane plane;
  double t = 1.;
  FootContactObserver::Report evidence;
  evidence.valid = true;
  evidence.calf_residual_nm.fill(7.);
  auto feet = FeetOnPlane(.06, -.04);
  const auto advance = [&](unsigned mode, int n) {
    const auto support = ContactFlags(mode);
    std::array<double, 4> trust{}, load{};
    for (int i = 0; i < 4; ++i) {
      evidence.state[i] = support[i] ? FootContactObserver::Consistent : FootContactObserver::Swing;
      trust[i] = support[i] ? 1. : 0.;
      load[i] = support[i] ? 70. : 0.;
    }
    for (int j = 0; j < n; ++j) {
      t += .004;
      plane.Observe(feet, evidence, trust, load, t, 0., 0., .004);
    }
  };
  advance(9, 50);
  EXPECT_FALSE(plane.slope(t, 0., 0.));
  for (double& z : feet.height_m) z -= .03;
  advance(6, 20);
  const auto slope = plane.slope(t, 0., 0.);
  ASSERT_TRUE(slope);
  EXPECT_NEAR((*slope)[0], .06, 1e-9);
  EXPECT_NEAR((*slope)[1], -.04, 1e-9);
  EXPECT_FALSE(plane.slope(t, .36, 0.));
  EXPECT_FALSE(plane.slope(t + .21, 0., 0.));
  advance(6, 120);
  EXPECT_FALSE(plane.slope(t, 0., 0.));
  advance(9, 20);
  ASSERT_TRUE(plane.slope(t, 0., 0.));
  evidence.state[1] = FootContactObserver::SlipCandidate;
  t += .004;
  plane.Observe(feet, evidence, {1,0,0,1}, {70,0,0,70}, t, 0., 0., .004);
  EXPECT_FALSE(plane.slope(t, 0., 0.));
}

TEST(LocalSupportPlane, RejectsWeakUnloadedSteepAndInconsistentFeet) {
  FootContactObserver::Report evidence;
  evidence.valid = true;
  evidence.state.fill(FootContactObserver::Consistent);
  evidence.calf_residual_nm.fill(5.);
  auto feet = FeetOnPlane(.05, .01);
  const auto fit = [&](double load) {
    LocalSupportPlane plane;
    for (int i = 1; i <= 30; ++i)
      plane.Observe(feet, evidence, {1., 1., 1., 0.}, {load, 40., 40., 0.}, .004*i, 0., 0., .004);
    return plane.slope(.12, 0., 0.);
  };
  ASSERT_TRUE(fit(40.));
  EXPECT_FALSE(fit(0.));
  evidence.state[0] = FootContactObserver::WeakSupportCandidate;
  EXPECT_FALSE(fit(40.));
  evidence.state[0] = FootContactObserver::Consistent;
  evidence.calf_residual_nm[0] = .2;
  EXPECT_FALSE(fit(40.));
  evidence.calf_residual_nm[0] = 4.;
  feet = FeetOnPlane(.18, .05);
  EXPECT_FALSE(fit(40.));
  feet = FeetOnPlane(0., 0.);
  feet.height_m[0] += .03;
  LocalSupportPlane plane;
  for (int i = 1; i <= 30; ++i)
    plane.Observe(feet, evidence, {1.,1.,1.,1.}, {40.,40.,40.,40.}, .004*i, 0., 0., .004);
  EXPECT_FALSE(plane.slope(.12, 0., 0.));
}

TEST(StopTransfer, DescentOnlyDuringFinalSwingDoesNotGrantSupport) {
  StanceContactTransfer transfer;
  PolicySample p;
  p.valid = true;
  p.mode = kTrotFrRlMode;
  p.next_contact_mode = kTrotFlRrMode;
  p.time_to_contact_change_s = .101;
  transfer.PrepareLanding(true, p, .004);
  const auto& out = transfer.output();
  EXPECT_EQ(out.descent.mode, kStanceMode);
  p.time_to_contact_change_s = .100;
  transfer.PrepareLanding(true, p, .004);
  p.time_to_contact_change_s = .096;
  transfer.PrepareLanding(true, p, .004);
  EXPECT_GT(out.descent.depth_m, 0.);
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

TEST(StopTransfer, AttitudeBrakeClosesRearTrackingGapWithoutInventingSupport) {
  // 17:09:25: FR/RL are the old diagonal, both return feet miss the 15 mm gate.
  auto feet = FeetOnPlane(0., 0.);
  feet.com_xy = std::array<double, 2>{-.12, 0.};
  feet.height_m[0] += .025;
  feet.height_m[1] += .023;
  feet.height_m[2] += .018;
  for (bool warning : {false, true}) {
    StanceContactTransfer transfer;
    transfer.Start(kTrotFrRlMode, std::nullopt, true);
    for (int i = 0; i < 28; ++i) transfer.Advance(feet, .004, false, false, warning);
    const auto& out = transfer.output();
    ASSERT_EQ(out.priority_leg, 2u);
    ASSERT_TRUE(out.landing_vertical_reference[2]);
    EXPECT_NEAR(out.landing_vertical_reference[2]->first, -.32 - (warning ? .005 : 0.), 1e-9);
    EXPECT_NEAR(out.landing_vertical_reference[1]->first, -.32, 1e-9);
    EXPECT_EQ(out.wbcContactMode(), kTrotFrRlMode);
    EXPECT_FALSE(out.complete);
    for (int i = 0; i < 100; ++i) transfer.Advance(feet, .004, false, false, warning);
    EXPECT_NEAR(out.landing_vertical_reference[2]->first, -.32, 1e-9);
    EXPECT_FALSE(out.complete);
  }
}

TEST(StopTransfer, StalledLandingUsesOnlyBoundedLocalAssistAndNeverGrantsTrust) {
  for (const auto mode : {6u, 9u}) {
    auto feet = FeetOnPlane(0., 0.);
    feet.com_xy = std::array<double, 2>{-.12, 0.};
    const int leg = mode == 6 ? 3 : 2;
    feet.height_m[leg] += .026;
    feet.height_m[mode == 9 ? 0 : 1] += .052;  // old diagonal disagrees
    StanceContactTransfer transfer;
    transfer.Start(mode, std::nullopt, true);
    const auto& out = transfer.output();
    auto advance = [&]() {
      transfer.Advance(feet, .004, false, false);
      transfer.ObserveSolution(true, {37.,37.,37.,37.}, 148., .004);
    };
    for (int i = 0; i < 5; ++i) advance();
    EXPECT_EQ(out.tracking_assist[leg], 0.);
    EXPECT_FALSE(out.redistribute);
    for (int i = 0; i < 24; ++i) advance();
    ASSERT_EQ(out.priority_leg, leg);
    EXPECT_TRUE(out.redistribute);
    EXPECT_DOUBLE_EQ(out.tracking_assist[leg], 1.);
    EXPECT_EQ(out.contactMode(), mode);
    EXPECT_EQ(out.wbcContactMode(), mode);
    EXPECT_FALSE(out.complete);
    EXPECT_DOUBLE_EQ(out.LandingKp(3*leg, 38., .1), 38.);
    EXPECT_DOUBLE_EQ(out.LandingKp(3*leg+1, 40., .01), 48.);
    EXPECT_DOUBLE_EQ(out.LandingKp(3*leg+2, 60., -.2), 65.);
    EXPECT_DOUBLE_EQ(out.LandingKp(3*leg+2, 199., .01), 200.);
    EXPECT_DOUBLE_EQ(out.LandingKp(3*(3-leg)+1, 40., .01), 40.);
    for (int i = 0; i < 100; ++i) advance();
    EXPECT_DOUBLE_EQ(out.tracking_assist[leg], 0.);
    EXPECT_FALSE(out.complete);
    transfer.Reset();
    EXPECT_DOUBLE_EQ(out.LandingKp(3*leg+2, 60., .02), 60.);
  }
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


TEST(StanceSupportGuard, WeakFootNeedsIndependentFrontRearAndCenterEvidence) {
  FootContactObserver::Report e;
  e.valid = true;
  e.state.fill(FootContactObserver::Consistent);
  std::array<double, 4> load{.3, 12., 58., 79.};
  EXPECT_FALSE(StanceSupportGuard::UnloadedFront(e, load, 150.));
  e.state[0] = FootContactObserver::WeakSupportCandidate;
  const auto leg = StanceSupportGuard::UnloadedFront(e, load, 150.);
  ASSERT_EQ(leg, 0u);
  StanceSupportGuard guard;
  for (int i = 0; i < 25; ++i) guard.Observe(true, -.12, .08, .08, .055, .004, leg);
  EXPECT_FALSE(guard.weakFrontLeg());
  for (int i = 0; i < 16; ++i) guard.Observe(true, -.12, .08, .08, .065, .004, leg);
  EXPECT_EQ(guard.weakFrontLeg(), 0u);
  EXPECT_FALSE(guard.ready());
  guard.Observe(false, -.12, .08, .08, .065, .004, leg);
  EXPECT_FALSE(guard.weakFrontLeg());
  e.state[2] = FootContactObserver::SlipCandidate;
  EXPECT_FALSE(StanceSupportGuard::UnloadedFront(e, load, 150.));
  e.state[2] = FootContactObserver::Consistent;
  load[3] = 20.;
  EXPECT_FALSE(StanceSupportGuard::UnloadedFront(e, load, 150.));
}

TEST(ParkedLoad, BiasIsLimitedToEquilibriumAndPhysicalBounds) {
  const StanceFeet feet{{{.26548,-.16121,-.24969}, {.24187,.16204,-.27348},
                         {-.04784,-.17254,-.2734}, {-.01373,.09998,-.28433}}};
  const double weight = 148.6215;
  const auto old = BalanceParkedStance(feet, {150.,150.,150.,150.}, weight);
  ASSERT_TRUE(old);
  const auto leg = (*old)[2] < (*old)[5] ? 0u : 1u;
  for (const auto cap : {150., 5.}) {
    std::array<double, 4> caps{150.,150.,150.,150.};
    caps[leg] = cap;
    const auto balanced = BalanceParkedStance(feet, caps, weight, leg);
    ASSERT_TRUE(balanced);
    EXPECT_GT((*balanced)[3 * leg + 2], (*old)[3 * leg + 2]);
    double sum = 0., mx = 0., my = 0.;
    for (std::size_t i = 0; i < 4; ++i) {
      const double fz = (*balanced)[3 * i + 2];
      EXPECT_GE(fz, .02 * weight - 1e-8);
      EXPECT_LE(fz, caps[i]);
      sum += fz;
      mx += feet[i][1] * fz;
      my -= feet[i][0] * fz;
    }
    EXPECT_NEAR(sum, weight, 1e-8);
    EXPECT_NEAR(mx, 0., 1e-8);
    EXPECT_NEAR(my, 0., 1e-8);
  }
}

TEST(StanceSupportGuard, RequiresContinuousValidSamplesAndSeparatesWeakSupportFromStart) {
  StanceSupportGuard guard;
  auto observe = [&](int count, double front, double offset, double dt = .004) {
    for (int i = 0; i < count; ++i) guard.Observe(true, 0., .080, front, offset, dt);
  };
  observe(24, .20, .075);
  EXPECT_FALSE(guard.ready());
  observe(1, .20, .075);
  EXPECT_TRUE(guard.ready());
  guard.Observe(true, -.14, .12, .35, .01, .004);
  EXPECT_FALSE(guard.ready());
  EXPECT_STREQ(guard.reason(), "pitch");
  observe(24, .45, .01);
  observe(1, .45, .01, .021);
  EXPECT_FALSE(guard.ready());
  observe(14, .19, .076);
  EXPECT_FALSE(guard.recovering());
  observe(1, .25, .09);
  observe(14, .19, .076);
  EXPECT_FALSE(guard.recovering());
  observe(1, .19, .076);
  EXPECT_TRUE(guard.recovering());
  observe(30, .21, .08);
  EXPECT_FALSE(guard.ready());
  observe(25, .30, .05);
  EXPECT_TRUE(guard.ready());
  guard.Observe(false, 0., .12, .4, .01, .004);
  EXPECT_FALSE(guard.ready());
  observe(30, .35, std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(guard.ready());
}

TEST(StanceSupportGuard, RecoveryCannotInventConfirmedFootAnchors) {
  StanceHeightRecovery recovery;
  for (bool confirmed : {false, true}) {
    recovery.StartAfterParking(.34, 0., confirmed, false);
    recovery.RequestParkedRecovery();
    const auto ref = recovery.Advance(.004, .34, .08, .6);
    ASSERT_TRUE(ref);
    EXPECT_EQ(ref->anchor_confirmed_support, confirmed);
  }
}

TEST(StanceForeAftHold, ParkingCorrectionRequiresAgreementWithCenter) {
  StanceForeAftHold hold;
  auto feet = FeetOnPlane(0., 0.);
  hold.Capture(feet, .80, 0., 0.);
  for (auto& p : feet.horizontal_m) p[0] += .02;
  for (int i = 0; i < 120; ++i) hold.Update(feet, .78, 0., 0., true, .004, true, -.03);
  EXPECT_DOUBLE_EQ(hold.acceleration(), 0.);
  for (int i = 0; i < 120; ++i) hold.Update(feet, .78, 0., 0., true, .004, true, .05);
  EXPECT_NEAR(hold.acceleration(), .20, 1e-12);
  hold.Capture(feet, .78, 0., 0.);
  EXPECT_DOUBLE_EQ(hold.acceleration(), 0.);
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
  guard.ObserveStance(.34,.2,true,.004, .34);
  for (int i=0;i<20;++i) guard.Update(.326,true,-.05,-.05,.2,.004);
  ASSERT_TRUE(guard.braking());
  guard.RequireNeutral();
  guard.FinishStop();
  for (int i=0;i<100;++i) {
    guard.ObserveStance(.332,.2,true,.004, .34);
    EXPECT_FALSE(guard.ObserveNeutral(i*.004,true,0.));
  }
  EXPECT_TRUE(guard.reverseInhibited());
  EXPECT_TRUE(guard.AllowsOtherMotion());
  EXPECT_NEAR(*guard.recoveryThreshold(),.335,1e-9);
  guard.ObserveStance(.34,.91,true,.004, .34);
  EXPECT_TRUE(guard.reverseInhibited());
  for (int i=0;i<20;++i) guard.ObserveStance(.34,.3,true,.004, .34);
  ASSERT_TRUE(guard.waitingNeutral());
  for (int i=0;i<40;++i) EXPECT_FALSE(guard.ObserveNeutral(1.,true,0.));
  EXPECT_FALSE(guard.ObserveNeutral(1.12,false,0.));
  EXPECT_FALSE(guard.ObserveNeutral(1.2,true,-.1));
  for (int i=0;i<25;++i) EXPECT_FALSE(guard.ObserveNeutral(2.+i*.004,true,0.));
  EXPECT_TRUE(guard.ObserveNeutral(2.1,true,0.));
  EXPECT_FALSE(guard.reverseBlocked());
}

TEST(LocalSupportPlane, UnloadedFrontIsComparedWithTheOtherThreeFeet) {
  LocalSupportPlane plane;
  FootContactObserver::Report evidence;
  evidence.valid = true;
  evidence.calf_residual_nm = {.02, 3.1, 12.5, 17.7};
  evidence.state.fill(FootContactObserver::Consistent);
  evidence.state[0] = FootContactObserver::WeakSupportCandidate;
  auto feet = FeetOnPlane(.06225, -.03);
  feet.height_m[0] += .0017;
  ASSERT_NEAR(feet.height_m[0] - feet.height_m[2], .0266, 1e-9);
  for (int i = 1; i <= 30; ++i)
    plane.Observe(feet, evidence, {1.,1.,1.,1.}, {.3,12.,58.,79.}, .004*i, 0., 0., .004);
  ASSERT_TRUE(plane.gaps());
  EXPECT_NEAR((*plane.gaps())[0], .0017, 1e-9);
  feet.height_m[0] += .030;
  plane.Observe(feet, evidence, {1.,1.,1.,1.}, {.3,12.,58.,79.}, .124, 0., 0., .004);
  ASSERT_TRUE(plane.gaps());
  EXPECT_NEAR((*plane.gaps())[0], .0317, 1e-9);
  evidence.state[1] = FootContactObserver::SlipCandidate;
  plane.Observe(feet, evidence, {1.,1.,1.,1.}, {.3,12.,58.,79.}, .128, 0., 0., .004);
  EXPECT_FALSE(plane.gaps());
}
}  // namespace custom_dog_control

TEST(ParkingReplay, StableTripodBoundaryRequiresIndependentEvidenceAndCompletedLoadRamp) {
  using namespace custom_dog_control;
  // FR remained ~8.1 mm above the three-foot plane with 7.43 N of QP
  // probe load and 0.085 rad of calf error at 15:05:37.
  for (int fault = 0; fault < 6; ++fault) {
    StanceContactTransfer transfer;
    transfer.Start(kTrotFlRrMode, std::nullopt, true);
    FootVerticalKinematics feet;
    feet.valid = feet.horizontal_valid = true;
    feet.horizontal_m = {{{.2,-.15},{.2,.15},{-.2,-.15},{-.2,.15}}};
    feet.height_m = {fault == 1 ? .020 : .0181, .010, 0., 0.};
    if (fault == 2) feet.velocity_mps[0] = .045;
    bool assisted = false;
    for (int i = 0; i < 150; ++i) {
      transfer.Advance(feet, .004, true, true);
      const auto& state = transfer.output();
      const bool probe = state.probe_fraction[0] >= .05;
      const double load = fault == 3 ? 0. : state.load_fraction[0] > .5 ? 24. : probe ? 7.43 : 0.;
      transfer.ObserveSolution(true, {load,50.,49.,48.}, 148.62, .004,
                               {.085,0.,0.,0.}, {fault != 4 && (fault != 5 || i % 10 != 0),false,false,false});
      const double kp = state.LandingKp(2, 57.6, .085);
      EXPECT_LE((kp - 57.6) * .085, 1.000001);
      EXPECT_DOUBLE_EQ(state.LandingKp(0, 38.4, .085), 38.4);
      assisted |= kp > 57.6;
      if (i < 60 || fault) EXPECT_DOUBLE_EQ(state.load_fraction[0], 0.);
      if (state.complete) break;
    }
    EXPECT_EQ(transfer.output().complete, fault == 0);
    if (!fault) EXPECT_TRUE(assisted);
  }
}

TEST(ParkingReplay, AttitudeWarningRebalancesOnlyExistingSupportBeforeQpDeficit) {
  using namespace custom_dog_control;
  StanceContactTransfer transfer;
  transfer.Start(kTrotFrRlMode, std::nullopt, true);
  FootVerticalKinematics feet;
  feet.valid = feet.horizontal_valid = true;
  feet.horizontal_m = {{{.2,-.15},{.2,.15},{-.2,-.15},{-.2,.15}}};
  feet.com_xy = std::array<double, 2>{};
  feet.height_m = {0., .038, .0175, 0.};
  transfer.Advance(feet, .004, false, false, true);
  EXPECT_TRUE(transfer.output().attitude_rebalance);
  EXPECT_TRUE(transfer.output().redistribute);
  EXPECT_TRUE(transfer.output().feet_relative_to_com);
  EXPECT_EQ(transfer.output().wbcContactMode(), kTrotFrRlMode);
  EXPECT_FALSE(transfer.output().complete);
  transfer.Reset();
  EXPECT_FALSE(transfer.output().attitude_rebalance);
}

TEST(ParkingReplay, RecordedTenMillimeterGapNeedsStableTripodAndIndependentResponse) {
  using namespace custom_dog_control;
  for (int fault = 0; fault <= 8; ++fault) {
    SCOPED_TRACE(fault);
    StanceContactTransfer transfer;
    transfer.Start(kTrotFlRrMode, std::nullopt, true);
    FootVerticalKinematics feet;
    feet.valid = feet.horizontal_valid = true;
    feet.horizontal_m = {{{.2,-.15},{.2,.15},{-.2,-.15},{-.2,.15}}};
    feet.height_m = {fault == 1 ? .023 : .02026, .010, 0., 0.};
    if (fault == 2) feet.velocity_mps[0] = .045;
    for (int i = 0; i < 260; ++i) {
      transfer.Advance(feet, fault == 7 && i % 30 == 0 ? .015 : .004, true, true, fault == 6);
      const auto& out = transfer.output();
      const double load = fault == 3 ? 0. : out.load_fraction[0] > .5 ? 24. :
                          out.probe_fraction[0] >= .05 ? 7.43 : 0.;
      transfer.ObserveSolution(true, {load,38.,77.,41.}, 148.62, .004,
          {fault == 8 ? .25 : .083,0.,0.,0.}, {fault != 4,false,false,false},
          {fault != 5,false,false,false});
      if (fault || i < 75) ASSERT_EQ(out.load_fraction[0], 0.) << i;
      if (out.complete) break;
    }
    EXPECT_EQ(transfer.output().complete, fault == 0);
  }
}

TEST(ParkingReplay, LateralRecoveryUsesDwellAndHysteresis) {
  custom_dog_control::StanceHeightRecovery recovery;
  recovery.StartAfterParking(.32, 0., true, false);
  auto sample = [&](double error, int cycles) {
    for (int i = 0; i < cycles; ++i) recovery.ObserveCenter(true, 0., .32, 0., .004, error);
    return recovery.Advance(.004, .32, .1, .2)->lateral_recenter;
  };
  EXPECT_FALSE(sample(.04, 30));
  EXPECT_TRUE(sample(.04, 10));
  EXPECT_TRUE(sample(.009, 10));
  EXPECT_FALSE(sample(.004, 1));
  EXPECT_FALSE(sample(.009, 100));
  EXPECT_TRUE(sample(-.02, 40));
  recovery.ObserveCenter(false, 0., .32, 0., .004, -.02);
  EXPECT_FALSE(sample(-.02, 1));
}

#include "custom_dog_control/control/Handoff.hpp"

namespace custom_dog_control {
TEST(Handoff, OnlyOppositeDiagonalsAcrossPlannedOverlap) {
  for (unsigned next : {6u, 9u}) {
    Handoff phase;
    const auto old = 15u-next;
    EXPECT_FALSE(phase.update(15, next, true));
    EXPECT_FALSE(phase.update(old, 15, false));
    EXPECT_FALSE(phase.update(15, old, true));
    EXPECT_FALSE(phase.update(old, 15, false));
    EXPECT_TRUE(phase.update(15, next, true));
    EXPECT_TRUE(phase.update(15, next, true));
    EXPECT_TRUE(phase.update(next, 15, false));
    EXPECT_FALSE(phase.update(next, 15, false));
    EXPECT_FALSE(phase.update(15, 15, false));
    EXPECT_FALSE(phase.update(15, old, true));
  }
}

TEST(Handoff, PreviewOnlyDuringEstablishedDiagonalAndBeforeStance) {
  Handoff phase;
  EXPECT_EQ(phase.preview(6, 15, .008, .020), 0.);
  phase.update(6, 15, false);
  EXPECT_EQ(phase.preview(6, 15, .008, 0.), 0.);
  EXPECT_EQ(phase.preview(6, 15, .021, .020), 0.);
  EXPECT_NEAR(phase.preview(6, 15, .015, .020), .5, 1e-9);
  EXPECT_EQ(phase.preview(6, 15, .008, .020), 1.);
  EXPECT_EQ(phase.preview(6, 9, .008, .020), 0.);
  EXPECT_EQ(phase.preview(9, 15, .008, .020), 0.);
  EXPECT_EQ(phase.preview(6, 15, NAN, .020), 0.);
}

TEST(Handoff, SmoothLoadTransferRespectsFrictionAndIndividualCaps) {
  for (unsigned next : {6u, 9u}) {
    const auto incoming = ContactFlags(next);
    double previous = 0.;
    for (int tick = 0; tick <= 50; ++tick) {
      ContactForces f{};
      std::array<double,4> caps{};
      for (int i = 0; i < 4; ++i) {
        caps[i] = std::min(150., (incoming[i] ? tick : 50-tick)*3.75);
        f[3*i+2] = std::min(caps[i], 75.);
        f[3*i] = 0.5*f[3*i+2];
        f[3*i+1] = -f[3*i];
      }
      const auto original = f;
      ShapeHandoff(f, caps, next, tick/50., 0., .5);
      EXPECT_EQ(f, original);
      ShapeHandoff(f, caps, next, tick/50., 1., .5);
      double before = 0., after = 0., share = 0.;
      for (int i = 0; i < 4; ++i) {
        const double z = f[3*i+2];
        before += original[3*i+2];
        after += z;
        if (incoming[i]) share += z;
        EXPECT_GE(z, 0.);
        EXPECT_LE(z, caps[i]);
        EXPECT_LE(std::abs(f[3*i]), .5*z);
        EXPECT_LE(std::abs(f[3*i+1]), .5*z);
      }
      EXPECT_NEAR(after, before, 1e-8);
      EXPECT_GE(share/after, previous-1e-10);
      previous = share/after;
      if (tick == 25) EXPECT_NEAR(previous, .5, 1e-10);
    }
    EXPECT_NEAR(previous, 1., 1e-10);
  }
}
}  // namespace custom_dog_control
