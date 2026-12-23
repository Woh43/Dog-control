#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/control/ContactForceReference.hpp"
#include "custom_dog_control/control/StanceLoadBalance.hpp"
#include "custom_dog_control/model/StaticSupport.hpp"
#include "custom_dog_control/nmpc/StopLandingReference.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/model.hpp>
using namespace custom_dog_control;

TEST(ParkedLoad, BalancesRecordedTiltWithoutAssigningEqualShares) {
  // Mean measured feet relative to URDF COM, 20:26:41 to 20:26:44.35.
  const StanceFeet feet{{{.26548,-.16121,-.24969}, {.24187,.16204,-.27348},
                         {-.04784,-.17254,-.2734}, {-.01373,.09998,-.28433}}};
  const double weight = 148.6215;
  const auto target = BalanceParkedStance(feet, {150.,150.,150.,150.}, weight);
  ASSERT_TRUE(target);
  double sum = 0., mx = 0., my = 0.;
  for (int i = 0; i < 4; ++i) {
    const double fz = (*target)[3*i+2];
    EXPECT_GE(fz, .02 * weight);
    EXPECT_DOUBLE_EQ((*target)[3*i], 0.);
    EXPECT_DOUBLE_EQ((*target)[3*i+1], 0.);
    sum += fz;
    mx += feet[i][1] * fz;
    my -= feet[i][0] * fz;
  }
  EXPECT_NEAR(sum, weight, 1e-8);
  EXPECT_NEAR(mx, 0., 1e-8);
  EXPECT_NEAR(my, 0., 1e-8);
  EXPECT_GT((*target)[2] + (*target)[5], .08 * weight);
  EXPECT_LT((*target)[2] + (*target)[5], .20 * weight);
}

TEST(ParkedLoad, RespectsCapsAndRejectsInfeasibleGeometry) {
  StanceFeet feet{{{.15,-.1,-.34}, {.15,.1,-.34}, {-.25,-.1,-.34}, {-.25,.1,-.34}}};
  auto result = BalanceParkedStance(feet, {40.,100.,100.,100.}, 160.);
  ASSERT_TRUE(result);
  EXPECT_NEAR((*result)[2], 40., 1e-8);
  EXPECT_NEAR((*result)[5], 60., 1e-8);
  EXPECT_NEAR((*result)[8], 40., 1e-8);
  EXPECT_NEAR((*result)[11], 20., 1e-8);
  EXPECT_FALSE(BalanceParkedStance(feet, {40.,40.,100.,100.}, 160.));
  EXPECT_FALSE(BalanceParkedStance({}, {100.,100.,100.,100.}, 160.));
  for (auto& foot : feet) foot[0] += .30;
  EXPECT_FALSE(BalanceParkedStance(feet, {100.,100.,100.,100.}, 160.));
  feet[0][0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(BalanceParkedStance(feet, {100.,100.,100.,100.}, 160.));
}

TEST(ParkedLeveling, RecordedStopsLevelWithBoundedJointsAndStationaryFeet) {
  RobotModel robot(CUSTOM_DOG_CONTROL_CANONICAL_URDF, {});
  const auto& model = robot.pin.getModel();
  auto& data = robot.pin.getData();
  std::array<int, kJointCount> slots;
  std::array<double, kJointCount> lower, upper;
  for (std::size_t j = 0; j < kJointCount; ++j) {
    const int i = model.joints[model.getJointId(std::string(kJointNames[j]))].idx_q();
    slots[j] = i - 6;
    lower[j] = model.lowerPositionLimit(i) + .15;
    upper[j] = model.upperPositionLimit(i) - .15;
    if (j % 3 == 0) {
      lower[j] = std::max(lower[j], -.65);
      upper[j] = std::min(upper[j], .65);
    }
  }
  // The 22:40:24.937 and 22:40:52.532 encoder/IMU poses, in hardware leg order.
  struct Stop {
    Eigen::Vector3d angles;
    double z;
    std::array<double, kJointCount> joints;
    bool recenter = false;
  };
  const Stop stops[] = {
      {{.1555804, -.193215, .12116}, .3285582,
       {-.0115109, .7649916, -1.4704983, .0124197, .4729772, -.9906133,
         .022931, .7309132, -1.7497901, .0291712, .6505486, -1.4899156}},
      {{.1466669, -.0747591, -.0435834}, .3380888,
       {.020962, .5342276, -1.3757755, .0311402, .6137136, -1.3246729,
         .0854536, .5768484, -1.4993211, .0073307, .6247399, -1.539867}},
      // 19:28:32, rear-biased support. Rotate the pose to exercise world XY.
      {{.83, -.22393718, -.00285924}, .30816746,
       {-.08708934, .36959076, -1.1680938, -.18487167, .30306965, -1.1346817,
         .02268863, .40694070, -1.5672053, -.02090144, .55612862, -1.7007778}, true}};
  for (const auto& stop : stops) {
    StopLandingReference generator(robot.pin, slots);
    Eigen::VectorXd measured = Eigen::VectorXd::Zero(2 * model.nq);
    measured.head<3>() = stop.angles;
    measured.segment<3>(3) << .2, -.1, stop.z;
    std::array<StanceJointReference, kJointCount> previous;
    for (std::size_t j = 0; j < kJointCount; ++j) {
      measured(6 + slots[j]) = stop.joints[j];
      previous[j] = {stop.joints[j], 0.};
    }
    for (int i = 0; i < 12; ++i) {
      EXPECT_FALSE(generator.AdvanceLift({.34, 0., 0., false}, measured, &previous, lower, upper, .004));
    }
    EXPECT_FALSE(generator.AdvanceLift({.34, 0., 0., true}, measured, &previous, lower, upper, 0.));
    auto feet = [&](const Eigen::VectorXd& rbd) {
      Eigen::VectorXd q(model.nq);
      q.head<3>() = rbd.segment<3>(3);
      q.segment<3>(3) = rbd.head<3>();
      q.tail<kJointCount>() = rbd.segment<kJointCount>(6);
      pinocchio::framesForwardKinematics(model, data, q);
      std::array<Eigen::Vector3d, kLegCount> positions;
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        positions[leg] = data.oMf[model.getFrameId(std::string(kFootFrameNames[leg]))].translation();
      }
      return positions;
    };
    constexpr double dt = .004;
    const auto anchors = feet(measured);
    Eigen::Vector3d previous_rate = Eigen::Vector3d::Zero();
    Eigen::Vector3d previous_attitude = stop.angles;
    double maximum_drift = 0., previous_shift_speed = 0.;
    const Eigen::Vector2d heading(std::cos(stop.angles.x()), std::sin(stop.angles.x()));
    for (int i = 0; i < 1600; ++i) {
      const auto sample = generator.AdvanceLift({.34, 0., 0., true, stop.recenter},
          measured, &previous, lower, upper, dt);
      if (!sample && i < 10) continue;  // 40 ms quiet qualification.
      ASSERT_TRUE(sample) << i;
      for (std::size_t j = 0; j < kJointCount; ++j) {
        const auto& joint = sample->joints[j];
        ASSERT_GE(joint.position, lower[j]);
        ASSERT_LE(joint.position, upper[j]);
        ASSERT_NEAR(joint.position, sample->rbd(6 + slots[j]), 1e-12);
        ASSERT_NEAR(joint.velocity, sample->rbd(model.nq + 6 + slots[j]), 1e-12);
        ASSERT_LE(std::abs(joint.velocity - previous[j].velocity), 40. * dt + 1e-10);
      }
      const auto rate = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(
          sample->rbd.head<3>(), sample->rbd.segment<3>(model.nq));
      ASSERT_LE(rate.cwiseAbs().maxCoeff(), .08 + 1e-10);
      ASSERT_LE((rate - previous_rate).cwiseAbs().maxCoeff(), .30 * dt + 1e-10);
      ASSERT_LT((sample->rbd.head<3>() - previous_attitude - .5 * dt * (rate + previous_rate)).norm(), 1e-10);
      previous_rate = rate;
      previous_attitude = sample->rbd.head<3>();
      const double speed = heading.dot(sample->rbd.segment<2>(model.nq + 3));
      ASSERT_LE(std::abs(speed), .020001);
      ASSERT_LE(std::abs(speed - previous_shift_speed), .10 * dt + 1e-9);
      previous_shift_speed = speed;
      ASSERT_LE(std::abs(sample->height.forward_shift_m), .030001);
      ASSERT_LE(heading.dot(sample->rbd.segment<2>(3) - measured.segment<2>(3)), .01001);
      previous = sample->joints;
      // Hold the final-stop measurement for 1.8 s first to exercise the lead
      // cap. With feedback following again, the same trajectory must resume.
      if ((stop.z > .33 || stop.recenter) && i < 450) {
        ASSERT_LE((sample->rbd.segment<2>(1) - stop.angles.tail<2>()).cwiseAbs().maxCoeff(), .04001);
      } else {
        measured = sample->rbd;
      }
      const auto current = feet(sample->rbd);
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        maximum_drift = std::max(maximum_drift, (current[leg] - anchors[leg]).norm());
      }
    }
    EXPECT_NEAR(measured(0), stop.angles(0), 1e-12);
    EXPECT_LT(measured.segment<2>(1).norm(), .001);
    const double shift = stop.recenter ? .030 : 0.;
    EXPECT_NEAR(measured(3), .2 + heading.x() * shift, 1e-6);
    EXPECT_NEAR(measured(4), -.1 + heading.y() * shift, 1e-6);
    EXPECT_NEAR(measured(5), .34, 1e-4);
    EXPECT_LT(maximum_drift, .002);
    if (stop.recenter) {
      generator.ResetLift();
      for (int i = 0; i < 60; ++i) {
        const auto ref = generator.AdvanceLift({.34, 0., 0., true, true},
            measured, &previous, lower, upper, dt);
        if (!ref && i < 10) continue;
        ASSERT_TRUE(ref);
        EXPECT_NEAR(ref->height.forward_shift_m, 0., 1e-6);
        previous = ref->joints;
        measured = ref->rbd;
      }
    }
    RecordProperty(stop.recenter ? "recenter_max_foot_drift_mm" : stop.z < .33 ? "second_stop_max_foot_drift_mm" : "last_stop_max_foot_drift_mm",
                   std::to_string(maximum_drift * 1000.));
  }
}
TEST(StaticSupport, StandingCanBalanceAndNoContactsCannot) {
  RobotModel robot(CUSTOM_DOG_CONTROL_CANONICAL_URDF, {});
  const auto &m = robot.pin.getModel();
  Eigen::VectorXd q = Eigen::VectorXd::Zero(m.nq);
  q[2] = .3;
  for (size_t k = 0; k < 12; ++k) {
    const auto idx =
        m.joints[m.getJointId(std::string(kJointNames[k]))].idx_q();
    q[idx] = k % 3 == 0 ? 0 : (k % 3 == 1 ? .8 : -1.6);
  }
  const auto standing =
      CheckStaticSupport(robot, q, {true, true, true, true}, .5);
  ASSERT_TRUE(standing.feasible);
  EXPECT_NEAR(standing.forces(2) + standing.forces(5) + standing.forces(8) +
                  standing.forces(11),
              robot.info.robotMass * 9.81, 1e-5);
  EXPECT_FALSE(
      CheckStaticSupport(robot, q, {false, false, false, false}, .5).feasible);
  EXPECT_FALSE(
      CheckStaticSupport(robot, q, {true, false, false, false}, .5).feasible);
  q[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(
      CheckStaticSupport(robot, q, {true, true, true, true}, .5).feasible);
}

TEST(StopContactLoad, IncomingRearFootSharesOneLivePolicyBudgetWithOldDiagonal) {
  // 13:37:29.382, order FR, FL, RR, RL. The signed four-foot policy
  // requests about 142 N. FR is still unavailable; RL just gained trust.
  const ContactForces policy{0., 0., -27.979, 8., 0., 56.849,
                             0., 0., 13.593, 0., -18., 99.384};
  const std::array<bool, 4> support{false, true, true, true};
  const double inf = std::numeric_limits<double>::infinity();
  const std::array<double, 4> caps{0., inf, inf, inf};
  const auto feasible = LimitContactForceReference(policy, policy, support, caps, .5);
  ASSERT_TRUE(feasible);
  const auto target = DistributeStopContactLoad(feasible->force, policy, {0., 1., 1., 1.},
                                                caps, 148.65, 30.3);
  ASSERT_TRUE(target);
  EXPECT_EQ((*target)[2], 0.);
  EXPECT_NEAR((*target)[5] + (*target)[8] + (*target)[11], 141.847, 1e-8);
  EXPECT_LT((*target)[5], 65.99);
  EXPECT_LT((*target)[8], 136.95);
  EXPECT_GT((*target)[11], 0.);
  EXPECT_NEAR((*target)[3] / (*target)[5], policy[3] / policy[5], 1e-12);

  ContactForces previous{};
  previous[5] = 65.99;
  previous[8] = 136.95;
  for (int i = 0; i < 150; ++i) {
    const auto next = SlewContactForceReference(previous, *target, 250. * .004);
    for (std::size_t j = 0; j < next.size(); ++j) {
      EXPECT_LE(std::abs(next[j] - previous[j]), 1. + 1e-10);
    }
    EXPECT_LE(next[5] + next[8] + next[11], previous[5] + previous[8] + previous[11] + 1e-10);
    previous = next;
  }
  EXPECT_EQ(previous, *target);
}

TEST(StopContactLoad, ReplacesUnavailableLoadOnlyOnQualifiedFeetWithinCapacity) {
  const double inf = std::numeric_limits<double>::infinity();
  ContactForces feasible{}, policy{};
  feasible[5] = 20.;
  feasible[8] = 50.;
  feasible[11] = 5.;  // RL probe, cannot be used to make up a deficit.
  policy[2] = 150.;  // The policy's load is on the unavailable FR.
  auto target = DistributeStopContactLoad(feasible, policy, {0., 1., 1., 0.},
                                          {0., 25., inf, 7.5}, 150., 30.);
  ASSERT_TRUE(target);
  EXPECT_DOUBLE_EQ((*target)[2], 0.);
  EXPECT_DOUBLE_EQ((*target)[5], 25.);
  EXPECT_DOUBLE_EQ((*target)[8], 120.);
  EXPECT_DOUBLE_EQ((*target)[11], 5.);
  target = DistributeStopContactLoad(feasible, policy, {0., 1., 1., 0.},
                                     {0., 25., 55., 7.5}, 150., 30.);
  ASSERT_TRUE(target);
  EXPECT_DOUBLE_EQ((*target)[5] + (*target)[8] + (*target)[11], 85.);

  for (const auto [signed_force, expected] :
       {std::pair<double, double>{600., 180.}, {-40., 120.}}) {
    policy[2] = signed_force;
    target = DistributeStopContactLoad(feasible, policy, {0., 1., 1., 0.},
                                       {0., inf, inf, 7.5}, 150., 30.);
    ASSERT_TRUE(target);
    EXPECT_DOUBLE_EQ((*target)[5] + (*target)[8] + (*target)[11], expected);
    EXPECT_DOUBLE_EQ((*target)[11], 5.);
  }
}

TEST(StaticSupport, SymmetricNominalStanceSupportsFourFeet) {
  RobotModel robot(CUSTOM_DOG_CONTROL_CANONICAL_URDF, {});
  const auto &m = robot.pin.getModel();
  Eigen::VectorXd q = Eigen::VectorXd::Zero(m.nq);
  q[2] = kDefaultNominalHeightM;
  for (size_t k = 0; k < kJointNames.size(); ++k) {
    const auto id = m.getJointId(std::string(kJointNames[k]));
    q[m.joints[id].idx_q()] = kDefaultNominalJointPositions[k];
  }
  auto &data = robot.pin.getData();
  pinocchio::framesForwardKinematics(m, data, q);
  for (size_t i = 0; i < kLegCount; ++i) {
    const auto id = m.getFrameId(std::string(kFootFrameNames[i]));
    const auto &foot = data.oMf[id].translation();
    EXPECT_NEAR(foot.x(), i < 2 ? 0.165 : -0.205, 1e-8);
    EXPECT_NEAR(foot.y(), i % 2 ? 0.13915 : -0.13915, 1e-8);
    EXPECT_NEAR(foot.z(), 0.026, 1e-8);
  }
  const auto stance =
      CheckStaticSupport(robot, q, {true, true, true, true}, 0.5, 0.026);
  ASSERT_TRUE(stance.feasible);
  EXPECT_LT(stance.residual, 1e-5);
  // Minimum-norm solution in FR, FL, RR, RL order for this battery and base COM.
  constexpr std::array<double, 4> normal{38.9486, 39.2444, 35.0664, 35.3622};
  for (size_t leg = 0; leg < normal.size(); ++leg) {
    EXPECT_NEAR(stance.forces(3 * leg + 2), normal[leg], 0.01);
  }
}

TEST(ReferenceGeometry, SmoothSwingPreservesHeightAndSupportAcrossPolicyUpdates) {
  RobotModel robot(CUSTOM_DOG_CONTROL_CANONICAL_URDF, {});
  const auto& model = robot.pin.getModel();
  auto& data = robot.pin.getData();
  std::array<int, kJointCount> slots;
  std::array<double, kJointCount> lower, upper;
  Eigen::VectorXd measured = Eigen::VectorXd::Zero(36);
  measured(5) = .34;
  PolicySample p;
  p.valid = true;
  p.touchdown_q[0] = .020;
  p.touchdown_q[1] = .012;
  p.touchdown_q[2] = .34;
  p.touchdown_time_s = 1.14;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const int j = model.joints[model.getJointId(std::string(kJointNames[i]))].idx_q();
    slots[i] = j - 6;
    lower[i] = model.lowerPositionLimit(j) + .15;
    upper[i] = model.upperPositionLimit(j) - .15;
    measured(j) = p.touchdown_q[j] = kDefaultNominalJointPositions[i];
  }
  StopLandingReference path(robot.pin, slots);
  auto foot = [&](const Eigen::VectorXd& rbd, std::size_t leg) -> Eigen::Vector3d {
    Eigen::VectorXd q = rbd.head(18);
    q.head<3>() = rbd.segment<3>(3);
    q.segment<3>(3) = rbd.head<3>();
    pinocchio::framesForwardKinematics(model, data, q);
    return data.oMf[model.getFrameId(std::string(kFootFrameNames[leg]))].translation();
  };
  // Both diagonals use the same 20 mm rearward nominal footprint. The
  // policy translates by 20 mm in x and 12 mm in y over this synthetic step.
  for (const auto mode : {kTrotFlRrMode, kTrotFrRlMode}) {
    p.mode = mode;
    const auto support = ContactFlags(mode);
    for (const double phase : {0., .25, .5, .75, .99999}) {
      SCOPED_TRACE(::testing::Message() << "mode=" << mode << " phase=" << phase);
      ++p.sequence;
      p.observation_time = 1. + phase * (p.touchdown_time_s - 1.);
      auto current = measured;
      current(3) += .020 * phase;  // New feedback must not recapture lift-off.
      auto ref = measured;
      ref(3) = .020 * phase;
      ref(4) = .012 * phase;
      ref(5) += .045 * 4. * phase * (1. - phase);
      // At mid-swing, move the instantaneous reference off the straight
      // path so simply returning the unmodified policy would fail the test.
      if (phase == .5) ref(3) -= .010;
      const auto original = ref;
      ASSERT_EQ(path.ShapeSwing(p, current, lower, upper, ref), 2u);
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const auto position = foot(ref, leg);
        const auto baseline = foot(original, leg);
        if (support[leg]) {
          EXPECT_LT((position - baseline).norm(), 1e-10);
          continue;
        }
        const double start_x = leg < 2 ? .165 : -.205;
        const double start_y = leg % 2 ? .13915 : -.13915;
        EXPECT_NEAR(position.z(), baseline.z(), .0001);
        if (phase <= .5) {
          const double fraction = phase == .25 ? .103515625 : phase;
          EXPECT_NEAR(position.x(), start_x + .020 * fraction, .0001);
          EXPECT_NEAR(position.y(), start_y + .012 * fraction, .0001);
        } else if (phase == .75) {
          EXPECT_GT(position.x(), baseline.x());
          EXPECT_LT(position.x(), start_x + .020);
        } else {
          EXPECT_NEAR(position.x(), start_x + .020, .0001);
          EXPECT_NEAR(position.y(), start_y + .012, .0001);
        }
      }
    }
    p.mode = kStanceMode;
    auto ref = measured;
    EXPECT_EQ(path.ShapeSwing(p, measured, lower, upper, ref), 0u);
  }
  // A fresh prediction at 50% may shift the nominal landing. Later SQP
  // updates cannot drag the foot sideways again just before support.
  StopLandingReference soft(robot.pin, slots, true);
  for (const auto mode : {kTrotFlRrMode, kTrotFrRlMode}) {
    p.mode = mode;
    p.touchdown_time_s = 1.2;
    for (const double phase : {0., .49, .5, .71, .85, .92, .99999}) {
      p.observation_time = 1. + phase * .2;
      p.touchdown_q[0] = phase < .50 ? .020 : phase < .60 ? .026 : .038;
      p.touchdown_q[1] = .012;
      ++p.sequence;
      auto ref = measured;
      ref(3) = .020 * phase;
      ref(4) = .012 * phase;
      ref(21) = .20;  // world base velocity in x
      ref(22) = -.10;
      const auto before = ref;
      ASSERT_EQ(soft.ShapeSwing(p, measured, lower, upper, ref), 2u);
      if (phase < .85) continue;
      auto advanced = ref;
      constexpr double dt = 1e-6;
      advanced.segment<3>(3) += dt * ref.segment<3>(21);
      advanced.segment<12>(6) += dt * ref.tail<12>();
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const auto position = foot(ref, leg);
        if (ContactFlags(mode)[leg]) {
          EXPECT_LT((position - foot(before, leg)).norm(), 1e-10);
          continue;
        }
        EXPECT_NEAR(position.x(), foot(measured, leg).x() + .026, .0001);
        EXPECT_NEAR(position.y(), foot(measured, leg).y() + .012, .0001);
        EXPECT_NEAR(position.z(), foot(measured, leg).z(), .0001);
        const Eigen::Vector3d world_speed = (foot(advanced, leg) - position) / dt;
        EXPECT_LT(world_speed.norm(), .001);
      }
    }
  }
  // Sweep both diagonals in two headings with a stationary policy. A
  // mid-swing update can adjust the unbiased endpoint, once, by 6 mm.
  for (double invalid : {-.001, .031, std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(StopLandingReference(robot.pin, slots, true, invalid), std::invalid_argument);
  }
  for (const double yaw : {0., 1.5707963267948966}) {
    const Eigen::Vector3d forward(std::cos(yaw), std::sin(yaw), 0.);
    for (const double update : {0., .006}) {
      StopLandingReference shifted(robot.pin, slots, true, .030);
      auto start = measured;
      start(0) = yaw;
      for (const auto mode : {kTrotFlRrMode, kTrotFrRlMode}) {
        PolicySample sample;
        sample.mode = mode;
        sample.valid = true;
        sample.touchdown_time_s = 1.2;
        sample.touchdown_q[2] = start(5);
        sample.touchdown_q[3] = yaw;
        for (int i = 6; i < 18; ++i) sample.touchdown_q[i] = start(i);
        for (int tick = 0; tick < 50; ++tick) {
          SCOPED_TRACE(::testing::Message() << "yaw=" << yaw << " update=" << update
                                           << " mode=" << mode << " tick=" << tick);
          const double phase = tick / 50.;
          sample.observation_time = 1. + phase * .2;
          ++sample.sequence;
          const double refresh = tick < 25 ? 0. : tick == 25 ? update : 2. * update;
          sample.touchdown_q[0] = refresh * forward.x();
          sample.touchdown_q[1] = refresh * forward.y();
          auto ref = start;
          ASSERT_EQ(shifted.ShapeSwing(sample, start, lower, upper, ref), 2u);
          auto advanced = ref;
          constexpr double dt = 1e-6;
          advanced.segment<12>(6) += dt * ref.tail<12>();
          for (std::size_t leg = 0; leg < kLegCount; ++leg) {
            const auto position = foot(ref, leg);
            const Eigen::Vector3d delta = position - foot(start, leg);
            const Eigen::Vector3d velocity = (foot(advanced, leg) - position) / dt;
            if (ContactFlags(mode)[leg]) {
              EXPECT_LT(delta.norm(), 1e-10);
              EXPECT_LT(velocity.norm(), 1e-10);
              continue;
            }
            const auto ramp = [](double x) {
              x = std::clamp(x, 0., 1.);
              return x*x*x * (10. + x * (-15. + 6.*x));
            };
            const double back = leg >= 2 ? .030 * ramp(phase / .85) : 0.;
            const double expected = update * ramp((phase - .5) / .30) - back;
            EXPECT_LT((delta - expected * forward).norm(), .0001);
            if (tick == 0 || phase >= .85) EXPECT_LT(velocity.norm(), .001);
          }
        }
      }
    }
  }
  // Vertical-only stop shaping must work without the optional XY spline,
  // including a stop that starts less than 50 ms before landing.
  for (const auto mode : {kTrotFlRrMode, kTrotFrRlMode}) {
    p.mode = mode;
    p.touchdown_time_s = 0.;
    p.time_to_contact_change_s = .04;
    StopSwingDescent descent;
    for (int i = 0; i <= 10; ++i) descent.Update(true, p, .004);
    auto lifted = measured;
    const auto contact = ContactFlags(mode);
    for (int leg = 0; leg < 4; ++leg) {
      if (contact[leg]) continue;
      lifted(6 + slots[3*leg+1]) += .15;
      lifted(6 + slots[3*leg+2]) -= .30;
    }
    auto ref = lifted;
    ASSERT_EQ(path.ShapeSwing(p, measured, lower, upper, ref, descent), 2u);
    for (int leg = 0; leg < 4; ++leg) {
      const Eigen::Vector3d delta = foot(ref, leg) - foot(lifted, leg);
      EXPECT_LT(delta.head<2>().norm(), .0001);
      EXPECT_NEAR(delta.z(), contact[leg] ? 0. : -descent.depth_m, .0001);
    }
    ref = measured;
    path.ShapeSwing(p, measured, lower, upper, ref, descent);
    EXPECT_LT((ref - measured).norm(), 1.e-9);
    ++p.sequence;
    ref = lifted;
    path.ShapeSwing(p, measured, lower, upper, ref, descent);
    EXPECT_LT((ref - lifted).norm(), 1.e-9);  // no second push on a policy update
  }
  // Parking close to center, followed by a later common fore-aft drift.
  StanceHeightReference request{.34, 0., 0., true, true};
  // Do not undo a deliberately rearward nominal footprint at rest.
  request.nominal_support_offset_m = -.010135575127;
  std::optional<PlantedStanceReference> sample;
  for (int i = 0; i < 20; ++i)
    sample = path.AdvanceLift(request, measured, nullptr, lower, upper, .004);
  ASSERT_TRUE(sample);
  EXPECT_NEAR(sample->height.forward_shift_m, 0., 1e-10);
  auto feedback = measured;
  for (int leg = 0; leg < 4; ++leg) feedback(6 + slots[3 * leg + 1]) -= .125;
  for (int i = 0; i < 80; ++i) {
    const auto before = sample->joints;
    sample = path.AdvanceLift(request, feedback, &before, lower, upper, .004);
    ASSERT_TRUE(sample);
  }
  EXPECT_GT(sample->height.forward_shift_m, .002);
  EXPECT_LT(sample->height.forward_shift_m, .01001);

  // Hold the measured base still and impose a known 90 mm center error.
  // Once the reference runs ahead, assisted WBC may ask for catch-up only
  // while the four-foot anchor is valid and tracking remains feasible.
  path.ResetLift();
  request.parked_four_support = true;
  request.weak_front_support = true;
  request.nominal_support_offset_m -= .09;
  ++request.episode;
  double previous_acceleration = 0.;
  sample.reset();
  for (int i = 0; i < 120; ++i) {
    sample = path.AdvanceLift(request, measured, sample ? &sample->joints : nullptr, lower, upper, .004);
    if (!sample) { EXPECT_LT(i, 10); continue; }
    EXPECT_LE(sample->forward_acceleration, .20);
    EXPECT_LE(std::abs(sample->forward_acceleration - previous_acceleration), .004001);
    previous_acceleration = sample->forward_acceleration;
  }
  ASSERT_TRUE(sample);
  EXPECT_GT(previous_acceleration, .01);
  auto stalled = sample->joints;
  stalled[0].position = measured(6 + slots[0]) + .19;
  sample = path.AdvanceLift(request, measured, &stalled, lower, upper, .004);
  if (sample) {
    EXPECT_FALSE(sample->support_quiet);
    EXPECT_DOUBLE_EQ(sample->forward_acceleration, 0.);
  }
}

TEST(ParkedLeveling, RecordedLeftRearTrackingStallRejoinsWithoutCommandStep) {
  RobotModel robot(CUSTOM_DOG_CONTROL_CANONICAL_URDF, {});
  const auto& model = robot.pin.getModel();
  std::array<int, kJointCount> slots{};
  std::array<double, kJointCount> lower{}, upper{};
  // 13:13:49.000, post-transfer stance. Hold the measured joints until the
  // command has unwound, then check the rest of the path with ideal tracking.
  const double feedback[] = {-.054162, .718130, -1.521086, -.062220, .871892, -1.696249,
                             -.058130, .546314, -1.724875, -.030353, .518052, -1.822279};
  const double sent[] = {-.068194, .713124, -1.524283, -.056351, .836339, -1.696157,
                         -.045539, .696516, -1.701275, -.031996, .699882, -1.795798};
  Eigen::VectorXd measured = Eigen::VectorXd::Zero(36);
  measured.head<6>() << 2.359665, -.232711, -.08229, -.157958, .258443, .276711;
  std::array<StanceJointReference, kJointCount> previous;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const int k = model.joints[model.getJointId(std::string(kJointNames[i]))].idx_q();
    slots[i] = k - 6;
    lower[i] = model.lowerPositionLimit(k) + .15;
    upper[i] = model.upperPositionLimit(k) - .15;
    measured(k) = feedback[i];
    previous[i] = {sent[i], 0.};
  }
  StopLandingReference path(robot.pin, slots);
  StanceHeightReference request{.32, 0., 0., true, true};
  request.parked_four_support = true;
  request.nominal_support_offset_m = -.00966;
  request.allow_tracking_replan = true;
  bool resumed = false, rejoined = false;
  for (int frame = 0; frame < 1400; ++frame) {
    const auto sample = path.AdvanceLift(request, measured, &previous, lower, upper, .004);
    if (!sample) { ASSERT_LT(frame, 32) << path.lift_status; continue; }
    rejoined |= std::string(path.lift_status) == "rejoining";
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto& joint = sample->joints[i];
      ASSERT_LE(std::abs(joint.velocity - previous[i].velocity), .160001);
      ASSERT_LE(std::abs(joint.position - previous[i].position), .008001);
      ASSERT_GE(joint.position, lower[i]);
      ASSERT_LE(joint.position, upper[i]);
    }
    previous = sample->joints;
    if (std::abs(previous[10].position - feedback[10]) < .10) resumed = true;
    if (resumed) measured = sample->rbd;
  }
  EXPECT_TRUE(rejoined);
  EXPECT_TRUE(resumed);
  EXPECT_NEAR(measured(5), .32, .002);
  EXPECT_NEAR(measured(1), 0., .005);
}

TEST(ParkedLeveling, ExistingAnchorWithRecordedSagReplansOnceAndLimitsLead) {
  RobotModel robot(CUSTOM_DOG_CONTROL_CANONICAL_URDF, {});
  const auto& model = robot.pin.getModel();
  std::array<int, kJointCount> slots{};
  std::array<double, kJointCount> lower{}, upper{};
  // Same stop before and after sinking. Both poses are held stationary.
  Eigen::VectorXd first = Eigen::VectorXd::Zero(36), low = first;
  first.head<6>() << 2.3495, -.1418, -.0797, -.1858, .2920, .2930;
  low.head<6>() << 2.3597, -.2327, -.0823, -.1580, .2584, .2767;
  const double initial[] = {-.05683,.72134,-1.51633, -.04177,.87332,-1.69954,
                            -.03387,.66966,-1.72371, -.01281,.67215,-1.82597};
  const double measured[] = {-.05416,.71813,-1.52109, -.06222,.87189,-1.69625,
                             -.05810,.54628,-1.72487, -.03035,.51802,-1.82226};
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const int k = model.joints[model.getJointId(std::string(kJointNames[i]))].idx_q();
    slots[i] = k - 6;
    lower[i] = model.lowerPositionLimit(k) + .15;
    upper[i] = model.upperPositionLimit(k) - .15;
    first(k) = initial[i];
    low(k) = measured[i];
  }
  StopLandingReference path(robot.pin, slots);
  StanceHeightReference target{.32, 0., 0., true, true};
  target.parked_four_support = true;
  target.weak_front_support = true;
  target.weak_front_leg = 0;
  target.nominal_support_offset_m = -.00966;
  std::optional<PlantedStanceReference> sample;
  for (int i = 0; i < 10; ++i)
    sample = path.AdvanceLift(target, first, sample ? &sample->joints : nullptr, lower, upper, .004);
  ASSERT_TRUE(sample);
  auto command = sample->joints;
  // The last stationary reference has a persistent tracking lag.
  for (auto& joint : command) joint.velocity = 0.;
  command[10] = {measured[10] + .182, 0.};
  // A missing support or an invalid observer cannot authorize re-registration.
  for (int i = 0; i < 35; ++i) {
    sample = path.AdvanceLift(target, low, &command, lower, upper, .004);
    ASSERT_TRUE(sample) << i << " " << path.lift_status;
    command = sample->joints;
    EXPECT_STRNE(path.lift_status, "rejoining");
  }
  target.allow_tracking_replan = true;
  bool entered = false;
  for (int i = 0; i < 900; ++i) {
    const auto last_xy = sample->rbd.segment<2>(3).eval();
    sample = path.AdvanceLift(target, low, &command, lower, upper, .004);
    ASSERT_TRUE(sample) << i << " " << path.lift_status;
    ASSERT_LE((sample->rbd.segment<2>(3) - last_xy).norm(), .000081);
    if (std::string(path.lift_status) == "rejoining") {
      EXPECT_GE(i, 19);
      entered = true;
    }
    for (std::size_t j = 0; j < kJointCount; ++j) {
      ASSERT_LE(std::abs(sample->joints[j].velocity - command[j].velocity), .160001);
      ASSERT_LE(std::abs(sample->joints[j].position - command[j].position), .008001);
      if (i > 500) ASSERT_LT(std::abs(sample->joints[j].position - measured[j]), .12);
    }
    command = sample->joints;
  }
  EXPECT_TRUE(entered);
  EXPECT_STREQ(path.lift_status, "tracking_lift");
  EXPECT_GT(sample->height.forward_shift_m, .002);
  EXPECT_LT(sample->height.forward_shift_m, .012);
  EXPECT_GT(sample->rbd(5), low(5));
  EXPECT_LE(sample->rbd(5), low(5) + .0061);
}
