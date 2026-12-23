#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <legged_wbc/WeightedWbc.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/control/StanceHeightRecovery.hpp"
#include "custom_dog_control/model/ModelValidator.hpp"
#include "custom_dog_control/model/RobotModel.hpp"
#include "custom_dog_control/nmpc/StopLandingReference.hpp"

namespace custom_dog_control {
namespace {
class WbcProbe : public legged::WeightedWbc {
 public:
  using legged::WeightedWbc::WeightedWbc;
  legged::Task Bounds(std::size_t mode) {
    contactFlag_ = ocs2::legged_robot::modeNumber2StanceLeg(mode);
    numContacts_ = std::count(contactFlag_.begin(), contactFlag_.end(), true);
    frictionCoeff_ = .5;
    return formulateFrictionConeTask();
  }
  std::size_t Columns() const { return getNumDecisionVars(); }
  legged::Task Dynamics() { return formulateFloatingBaseEomTask(); }
  legged::Task StationaryFeet() { return formulateNoContactMotionTask(); }
  legged::Task LandingTask() {
    swingKp_ = 500.;
    swingKd_ = 45.;
    return formulateSwingLegTask();
  }
  legged::Task TorqueBounds() {
    torqueLimits_.resize(3);
    torqueLimits_ << 23.7, 23.7, 45.;
    return formulateTorqueLimitsTask();
  }
  void PrepareBaseTask(const ocs2::vector_t& state, const ocs2::vector_t& input,
                       const ocs2::vector_t& measured, std::size_t mode = 15) {
    legged::WbcBase::update(state, input, measured, mode, .002);
  }
  Eigen::Vector3d MeasuredFootPosition(std::size_t foot) {
    eeKinematics_->setPinocchioInterface(pinocchioInterfaceMeasured_);
    return eeKinematics_->getPosition(ocs2::vector_t()).at(foot);
  }
  legged::Task BaseTask(const ocs2::vector_t& state, const ocs2::vector_t& input,
                       const ocs2::vector_t& measured) {
    basePositionKp_ << 0., 0., 80.;
    basePositionKd_ << 0., 0., 15.;
    PrepareBaseTask(state, input, measured);
    return formulateBaseAccelTask(state, input, .002);
  }
};
class WbcContactBounds : public ::testing::Test {
 protected:
  RobotModel robot{CUSTOM_DOG_CONTROL_CANONICAL_URDF, {}};
  ocs2::CentroidalModelPinocchioMapping mapping{robot.info};
  ocs2::PinocchioEndEffectorKinematics kinematics{
      robot.pin, mapping, {"FR_foot", "FL_foot", "RR_foot", "RL_foot"}};
  WbcProbe wbc{robot.pin, robot.info, kinematics};
};
TEST_F(WbcContactBounds, DefaultDoesNotAlterFrictionCone) {
  const auto task = wbc.Bounds(15);
  EXPECT_EQ(task.d_.rows(), 20);
  auto x = ocs2::vector_t::Zero(wbc.Columns()).eval();
  for (int i = 0; i < 4; ++i) x(robot.info.generalizedCoordinatesNum + 3*i + 2) = 100.;
  EXPECT_LE((task.d_ * x - task.f_).maxCoeff(), 0.);
}
TEST_F(WbcContactBounds, UpperBoundsAreQpInequalitiesAndKeepUnilateralContact) {
  ocs2::vector_t caps(4);
  caps << std::numeric_limits<double>::infinity(), 10., 20., std::numeric_limits<double>::infinity();
  wbc.setContactNormalForceUpperBounds(caps);
  const auto task = wbc.Bounds(15);
  ASSERT_EQ(task.d_.rows(), 22);
  auto x = ocs2::vector_t::Zero(wbc.Columns()).eval();
  const auto fl = robot.info.generalizedCoordinatesNum + 5;
  x(fl) = 10.; EXPECT_LE((task.d_ * x - task.f_).maxCoeff(), 0.);
  x(fl) = 11.; EXPECT_NEAR((task.d_ * x - task.f_).maxCoeff(), 1., 1e-12);
  x(fl) = -1.; EXPECT_NEAR((task.d_ * x - task.f_).maxCoeff(), 1., 1e-12);
}
TEST_F(WbcContactBounds, SwingForcesRemainExactlyZero) {
  ocs2::vector_t caps(4);
  caps << std::numeric_limits<double>::infinity(), 0., 0., std::numeric_limits<double>::infinity();
  wbc.setContactNormalForceUpperBounds(caps);
  const auto task = wbc.Bounds(9);
  EXPECT_EQ(task.a_.rows(), 6); EXPECT_EQ(task.d_.rows(), 16);
  auto x = ocs2::vector_t::Zero(wbc.Columns()).eval();
  x(robot.info.generalizedCoordinatesNum + 5) = 1.;
  EXPECT_DOUBLE_EQ((task.a_ * x - task.b_).norm(), 1.);
}
TEST_F(WbcContactBounds, InvalidBoundsCannotSilentlyDisableProtection) {
  EXPECT_THROW(wbc.setContactNormalForceUpperBounds(ocs2::vector_t::Zero(3)), std::invalid_argument);
  auto caps = ocs2::vector_t::Zero(4).eval();
  caps(2) = -1.; EXPECT_THROW(wbc.setContactNormalForceUpperBounds(caps), std::invalid_argument);
  caps(2) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(wbc.setContactNormalForceUpperBounds(caps), std::invalid_argument);
}
TEST_F(WbcContactBounds, LandingFeetHaveWeightedMotionTasksAndRetainForceBounds) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = .32;
  measured(5) = .30;
  wbc.PrepareBaseTask(state, input, measured);
  EXPECT_EQ(wbc.StationaryFeet().a_.rows(), 12);
  EXPECT_EQ(wbc.LandingTask().a_.rows(), 0);
  const auto hardForceBounds = wbc.Bounds(15);

  wbc.setContactMotionWeights({1., 0., 1., 0.});
  wbc.PrepareBaseTask(state, input, measured);
  const auto initial = wbc.LandingTask();
  EXPECT_EQ(wbc.StationaryFeet().a_.rows(), 6);
  ASSERT_EQ(initial.a_.rows(), 6);
  wbc.setContactMotionWeights({1., 0., 1., .75});
  wbc.PrepareBaseTask(state, input, measured);
  const auto ramp = wbc.LandingTask();
  const auto rampForceBounds = wbc.Bounds(15);
  ASSERT_EQ(ramp.a_.rows(), 6);
  EXPECT_EQ(wbc.StationaryFeet().a_.rows(), 6);
  EXPECT_NEAR((ramp.a_.topRows(3) - initial.a_.topRows(3)).norm(), 0., 1e-12);
  EXPECT_NEAR((ramp.a_.bottomRows(3) - .25 * initial.a_.bottomRows(3)).norm(), 0., 1e-12);
  EXPECT_NEAR((ramp.b_.tail(3) - .25 * initial.b_.tail(3)).norm(), 0., 1e-12);
  EXPECT_EQ(rampForceBounds.a_.rows(), hardForceBounds.a_.rows());
  EXPECT_NEAR((rampForceBounds.d_ - hardForceBounds.d_).norm(), 0., 1e-12);

  wbc.setContactMotionWeights({1., 1., 1., 1.});
  wbc.PrepareBaseTask(state, input, measured);
  EXPECT_EQ(wbc.StationaryFeet().a_.rows(), 12);
  EXPECT_EQ(wbc.LandingTask().a_.rows(), 0);
  const std::array<ocs2::scalar_t, 4> invalid{
      1., 1., 0., std::numeric_limits<double>::quiet_NaN()};
  EXPECT_THROW(wbc.setContactMotionWeights(invalid), std::invalid_argument);
}
TEST_F(WbcContactBounds, StopLandingUsesSharedWorldReferenceAndCapsVerticalAcceleration) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  const auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(6) = .1;
  state(8) = measured(5) = .31;
  wbc.PrepareBaseTask(state, input, measured, kTrotFrRlMode);
  const auto stationary = wbc.StationaryFeet();
  const auto ordinary = wbc.LandingTask();
  const auto originalFootPosition = wbc.MeasuredFootPosition(1);
  legged::WbcBase::StopLandingReferences references{};
  references[1].emplace(originalFootPosition + Eigen::Vector3d(0., 0., -.02),
                        Eigen::Vector3d(0., 0., -.1));
  wbc.setStopLandingReferences(references);
  const auto landing = wbc.LandingTask();
  ASSERT_EQ(landing.a_.rows(), 6);
  EXPECT_NEAR((landing.a_ - ordinary.a_).norm(), 0., 1e-12);
  EXPECT_NEAR(landing.b_(0), 0., 1e-12);
  EXPECT_NEAR(landing.b_(1), 0., 1e-12);
  EXPECT_NEAR(landing.b_(2), -4., 1e-12);
  EXPECT_NEAR((landing.b_.tail(3) - ordinary.b_.tail(3)).norm(), 0., 1e-12);
  EXPECT_NEAR((wbc.StationaryFeet().a_ - stationary.a_).norm(), 0., 1e-12);
  EXPECT_NEAR((wbc.StationaryFeet().b_ - stationary.b_).norm(), 0., 1e-12);

  measured(3) = .01;
  measured(5) = .33;
  measured(robot.info.generalizedCoordinatesNum + 5) = .07;
  references[1].emplace(originalFootPosition + Eigen::Vector3d(0., 0., .02),
                        Eigen::Vector3d(0., 0., .08));
  wbc.setStopLandingReferences(references);
  wbc.PrepareBaseTask(state, input, measured, kTrotFrRlMode);
  const auto moved = wbc.LandingTask();
  EXPECT_NEAR(moved.b_(0), -5., 1e-12);
  EXPECT_NEAR(moved.b_(2), .45, 1e-12);

  auto invalid = references;
  invalid[1]->second.z() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(wbc.setStopLandingReferences(invalid), std::invalid_argument);
  EXPECT_NEAR((wbc.LandingTask().b_ - moved.b_).norm(), 0., 1e-12);
  wbc.setStopLandingReferences({});
  EXPECT_GT(wbc.LandingTask().b_(0), 40.);
  wbc.setStopLandingReferences(references);
  EXPECT_NEAR((wbc.LandingTask().b_ - moved.b_).norm(), 0., 1e-12);
}

TEST_F(WbcContactBounds, StopLandingJointTargetsMatchFootKinematicsAndHoldAfterLoading) {
  // Controller cycle 4947 of the December 1 stop replay. FL/RR were already
  // supporting, and the FR foot was 27.9 mm above their lower foot.
  const std::array<double, kJointCount> feedback_position{
      -.01429781, .69922781, -1.66986489, -.04504412, .72397631, -1.55269551,
      .01042044, .69595623, -1.61508179, -.04216641, .71728182, -1.64444995};
  const std::array<double, kJointCount> feedback_velocity{
      .02326422, .13958532, -.11244372, -.03877370, .09305687, -.00775474,
      .06979266, .09305687, .00581605, .05040581, -.01938685, .28304800};
  std::array<StanceJointReference, kJointCount> previous{{
      {-.01243983, .13925639}, {.69863916, -.07148049}, {-1.66846073, -.03784276},
      {-.04280202, .11666577}, {.71924839, -.11111486}, {-1.54808895, .27723575},
      {.01110443, -.03650478}, {.68936142, -.31699236}, {-1.60712743, .52461252},
      {-.03988592, -.02509413}, {.71145405, -.24719685}, {-1.63691246, .63235629}}};
  const auto validation = ModelValidator::Validate(robot.pin, robot.info);
  ASSERT_TRUE(validation.ok) << validation.Summary();
  const auto& model = robot.pin.getModel();
  auto& data = robot.pin.getData();
  const auto fr = model.getFrameId("FR_foot");
  const auto fl = model.getFrameId("FL_foot");
  const auto rr = model.getFrameId("RR_foot");
  const auto rl = model.getFrameId("RL_foot");

  constexpr int coordinates = 6 + kJointCount;
  auto measured = ocs2::vector_t::Zero(2 * coordinates).eval();
  measured.head<3>() << -3.03031140, -.02744297, -.01090401;
  measured.segment<3>(3) << -1.12207088, -.82996890, .32332790;
  measured.segment<3>(coordinates) << -.12619500, -.10056811, -.00782508;
  measured.segment<3>(coordinates + 3) << -.03199178, .03475459, .02105458;
  auto q = ocs2::vector_t::Zero(coordinates).eval();
  auto v = ocs2::vector_t::Zero(coordinates).eval();
  q.head<3>() = measured.segment<3>(3);
  q.segment<3>(3) = measured.head<3>();
  v.head<3>() = measured.segment<3>(coordinates + 3);
  v.segment<3>(3) = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(
      q.segment<3>(3), measured.segment<3>(coordinates));
  std::array<double, kJointCount> lower{}, upper{};
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const int index = 6 + validation.model_joint_slots[i];
    measured(index) = q(index) = feedback_position[i];
    measured(coordinates + index) = v(index) = feedback_velocity[i];
    lower[i] = model.lowerPositionLimit(index) + .03;
    upper[i] = model.upperPositionLimit(index) - .03;
  }
  pinocchio::framesForwardKinematics(model, data, q);
  const Eigen::Vector3d measured_fr = data.oMf[fr].translation();
  const double support_height = std::min(data.oMf[fl].translation().z(),
                                         data.oMf[rr].translation().z());
  // Reproject the recorded joint angles using the symmetric URDF geometry.
  EXPECT_NEAR(measured_fr.z() - support_height, .02785321, 1e-7);
  const double measured_rl_z = data.oMf[rl].translation().z();
  const auto old_q = q;
  const auto old_v = v;

  StanceContactTransferOutput transfer;
  transfer.active = true;
  transfer.previous_contact_mode = kTrotFlRrMode;
  transfer.load_fraction = {0., 1., 1., .875};
  transfer.landing_vertical_reference[0] = std::make_pair(measured_fr.z() - q(2) - .025, -.14995367);
  transfer.landing_vertical_reference[3] = std::make_pair(support_height - q(2),
      -.01035758 - 5. * (measured_rl_z - support_height));
  StopLandingReference landing(robot.pin, validation.model_joint_slots);
  constexpr double dt = .004;
  constexpr double entry_deceleration = 400.;
  auto inherited_trot = previous;
  inherited_trot[2] = {feedback_position[2], 6.25};
  const auto entry = landing.Advance(transfer, measured, &inherited_trot, lower, upper,
                                     dt, entry_deceleration);
  ASSERT_TRUE(entry[0]);
  const auto entry_calf = entry[0]->joints[2];
  EXPECT_GT(entry_calf.velocity, 2.);
  EXPECT_LT(entry_calf.velocity, inherited_trot[2].velocity);
  EXPECT_LE(inherited_trot[2].velocity - entry_calf.velocity, entry_deceleration * dt + 1e-12);
  EXPECT_NEAR(entry_calf.position, inherited_trot[2].position + dt * entry_calf.velocity, 1e-12);
  landing.Reset();

  const auto old_rl = previous[9];
  StopLandingLegReference final_fr;
  // Hold feedback fixed to isolate the reference generator from robot motion.
  for (int cycle = 0; cycle < 80; ++cycle) {
    SCOPED_TRACE(cycle);
    if (cycle == 1) {
      transfer.load_fraction[3] = 1.;
      transfer.landing_vertical_reference[3].reset();
    }
    const auto targets = landing.Advance(transfer, measured, &previous, lower, upper, dt,
                                         entry_deceleration);
    ASSERT_TRUE(targets[0]);
    EXPECT_FALSE(targets[1]);
    EXPECT_FALSE(targets[2]);
    ASSERT_TRUE(targets[3]);
    q = old_q;
    v = old_v;
    for (const std::size_t leg : {0U, 3U}) {
      for (std::size_t joint = 0; joint < kJointsPerLeg; ++joint) {
        const auto i = leg * kJointsPerLeg + joint;
        const int index = 6 + validation.model_joint_slots[i];
        const auto next = targets[leg]->joints[joint];
        EXPECT_LE(std::abs(next.position - previous[i].position), 2. * dt + 1e-12);
        EXPECT_NEAR(next.velocity, (next.position - previous[i].position) / dt, 1e-12);
        EXPECT_LE(std::abs(next.velocity), 2. + 1e-12);
        EXPECT_LE(std::abs(next.position - feedback_position[i]), .18 + 1e-12);
        EXPECT_GE(next.position, lower[i]);
        EXPECT_LE(next.position, upper[i]);
        if (std::abs(next.position - feedback_position[i]) < .18 - 1e-10) {
          EXPECT_LE(std::abs(next.velocity - previous[i].velocity), 40. * dt + 1e-12);
        }
        if (leg == 3 && cycle > 12) {
          EXPECT_DOUBLE_EQ(next.position, previous[i].position);
          EXPECT_DOUBLE_EQ(next.velocity, 0.);
        }
        q(index) = next.position;
        v(index) = next.velocity;
        previous[i] = next;
      }
    }
    pinocchio::forwardKinematics(model, data, q, v);
    pinocchio::updateFramePlacements(model, data);
    EXPECT_TRUE(targets[0]->world_position.isApprox(data.oMf[fr].translation(), 1e-12));
    EXPECT_TRUE(targets[0]->world_velocity.isApprox(pinocchio::getFrameVelocity(
        model, data, fr, pinocchio::LOCAL_WORLD_ALIGNED).linear(), 1e-12));
    EXPECT_TRUE(targets[3]->world_position.isApprox(data.oMf[rl].translation(), 1e-12));
    EXPECT_TRUE(targets[3]->world_velocity.isApprox(pinocchio::getFrameVelocity(
        model, data, rl, pinocchio::LOCAL_WORLD_ALIGNED).linear(), 1e-12));
    final_fr = *targets[0];
  }
  EXPECT_LT(final_fr.world_position.z() - support_height, .015);
  EXPECT_LT((final_fr.world_position - measured_fr).head<2>().norm(), .01);
  EXPECT_NE(previous[9].position, old_rl.position);

  pinocchio::forwardKinematics(model, data, old_q, old_v);
  pinocchio::updateFramePlacements(model, data);
  const Eigen::Vector3d measured_fr_velocity = pinocchio::getFrameVelocity(
      model, data, fr, pinocchio::LOCAL_WORLD_ALIGNED).linear();
  wbc.PrepareBaseTask(ocs2::vector_t::Zero(robot.info.stateDim),
                      ocs2::vector_t::Zero(robot.info.inputDim), measured, transfer.contactMode());
  legged::WbcBase::StopLandingReferences references{};
  references[0].emplace(measured_fr, measured_fr_velocity);
  wbc.setStopLandingReferences(references);
  const auto bias = wbc.LandingTask().b_;
  references[0].emplace(final_fr.world_position, final_fr.world_velocity);
  wbc.setStopLandingReferences(references);
  Eigen::Vector3d expected_acceleration = 500. * (final_fr.world_position - measured_fr) +
      45. * (final_fr.world_velocity - measured_fr_velocity);
  expected_acceleration.z() = std::clamp(expected_acceleration.z(), -4., 4.);
  const auto task = wbc.LandingTask();
  ASSERT_EQ(task.b_.size(), 3);
  EXPECT_TRUE((task.b_ - bias).isApprox(expected_acceleration, 1e-12));

  // A position bound takes priority over the acceleration limit.
  lower[0] = upper[0] = feedback_position[0];
  const auto locked = landing.Advance(transfer, measured, &previous, lower, upper, dt,
                                     entry_deceleration);
  ASSERT_TRUE(locked[0]);
  EXPECT_DOUBLE_EQ(locked[0]->joints[0].position, feedback_position[0]);
  EXPECT_DOUBLE_EQ(locked[0]->joints[0].velocity, 0.);
}

TEST_F(WbcContactBounds, StanceCorrectionFollowsHeadingWithoutChangingVerticalTask) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = measured(5) = .34;
  state(9) = measured(0) = .5 * std::acos(-1.);
  const auto baseline = wbc.BaseTask(state, input, measured);
  wbc.setStanceForwardAcceleration(.30);
  const auto held = wbc.BaseTask(state, input, measured);
  EXPECT_NEAR((held.b_ - baseline.b_)(0), 0., 1e-10);
  EXPECT_NEAR((held.b_ - baseline.b_)(1), .30, 1e-10);
  EXPECT_NEAR((held.b_ - baseline.b_).tail(4).norm(), 0., 1e-10);
  wbc.setStanceForwardAcceleration(0.);
  EXPECT_NEAR((wbc.BaseTask(state, input, measured).b_ - baseline.b_).norm(), 0., 1e-10);
  EXPECT_THROW(wbc.setStanceForwardAcceleration(.4), std::invalid_argument);
}

TEST_F(WbcContactBounds, BaseHeightTelemetryIncludesFeedbackAndNeverReplaysPreviousTask) {
  EXPECT_TRUE(std::isnan(wbc.lastBaseVerticalAccelerationTarget()));
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = measured(5) = .34;
  const auto nominal = wbc.BaseTask(state, input, measured);
  ASSERT_TRUE(nominal.b_.allFinite());
  EXPECT_DOUBLE_EQ(wbc.lastBaseVerticalAccelerationTarget(), nominal.b_(2));
  measured(5) -= .03;
  measured(robot.info.generalizedCoordinatesNum + 5) = -.2;
  const auto feedback = wbc.BaseTask(state, input, measured);
  EXPECT_NEAR(feedback.b_(2) - nominal.b_(2), 80. * .03 + 15. * .2, 1e-10);
  EXPECT_DOUBLE_EQ(wbc.lastBaseVerticalAccelerationTarget(), feedback.b_(2));
  wbc.PrepareBaseTask(state, input, measured);
  EXPECT_TRUE(std::isnan(wbc.lastBaseVerticalAccelerationTarget()));
}
TEST_F(WbcContactBounds, DynamicTorqueReservationIsAHardPerJointConstraint) {
  auto caps = ocs2::vector_t::Constant(12, 100.).eval();
  caps(1) = 4.;
  wbc.setJointTorqueUpperBounds(caps);
  const auto task = wbc.TorqueBounds();
  const auto column = robot.info.generalizedCoordinatesNum + 12 + 1;
  auto x = ocs2::vector_t::Zero(wbc.Columns()).eval();
  x(column) = 4.; EXPECT_LE((task.d_ * x - task.f_).maxCoeff(), 0.);
  x(column) = 4.1; EXPECT_NEAR((task.d_ * x - task.f_).maxCoeff(), .1, 1e-12);
  x(column) = -4.1; EXPECT_NEAR((task.d_ * x - task.f_).maxCoeff(), .1, 1e-12);
  EXPECT_DOUBLE_EQ(task.f_(0), 23.7);  // An override can never raise nominal limits.
  EXPECT_THROW(wbc.setJointTorqueUpperBounds(ocs2::vector_t::Zero(11)), std::invalid_argument);
  caps(1) = -1.; EXPECT_THROW(wbc.setJointTorqueUpperBounds(caps), std::invalid_argument);
}
TEST_F(WbcContactBounds, MotorPdIsIncludedInDynamicsAndSignedTotalTorqueBounds) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = measured(5) = .34;
  wbc.PrepareBaseTask(state, input, measured);
  const auto baseline = wbc.Dynamics();
  auto pd = ocs2::vector_t::Zero(12).eval();
  auto lower = pd, upper = pd;
  pd(1) = -6.; lower(1) = -10.; upper(1) = -4.;
  wbc.setMotorPdTorqueModel(pd, lower, upper);
  const auto dynamics = wbc.Dynamics();
  EXPECT_LT((dynamics.a_ - baseline.a_).norm(), 1e-12);
  EXPECT_LT((dynamics.b_.head(6) - baseline.b_.head(6)).norm(), 1e-12);
  EXPECT_LT((dynamics.b_.tail(12) - baseline.b_.tail(12) - pd).norm(), 1e-12);
  const auto task = wbc.TorqueBounds();
  const auto column = robot.info.generalizedCoordinatesNum + 12 + 1;
  auto x = ocs2::vector_t::Zero(wbc.Columns()).eval();
  x(column) = -13.7; EXPECT_LE((task.d_ * x - task.f_).maxCoeff(), 1e-12);
  x(column) = -13.8; EXPECT_NEAR((task.d_ * x - task.f_).maxCoeff(), .1, 1e-12);
  x(column) = 23.8; EXPECT_NEAR((task.d_ * x - task.f_).maxCoeff(), .1, 1e-12);
  EXPECT_THROW(wbc.setMotorPdTorqueModel(upper, lower, pd), std::invalid_argument);
  EXPECT_THROW(wbc.setMotorPdTorqueModel(pd.head(11), lower, upper), std::invalid_argument);
  wbc.setMotorPdTorqueModel(ocs2::vector_t::Zero(12), ocs2::vector_t::Zero(12), ocs2::vector_t::Zero(12));
  EXPECT_LT((wbc.Dynamics().b_ - baseline.b_).norm(), 1e-12);
}
TEST_F(WbcContactBounds, CentroidalDecisionTaskMatchesLegacyForSameJointAcceleration) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = measured(5) = .34;
  wbc.BaseTask(state, input, measured);  // Seed a real previous input.
  for (int i = 0; i < 12; ++i) input(12 + i) = .03 * (i + 1);
  const auto legacy = wbc.BaseTask(state, input, measured);
  wbc.setUseJointAccelerationDecision(true);
  const auto coupled = wbc.BaseTask(state, input, measured);
  const auto coupling = coupled.a_.block(0, 6, 6, 12).eval();
  const auto desiredAcceleration = (input.tail(12) / .002).eval();
  ASSERT_GT(coupling.norm(), 1e-5);
  EXPECT_LT((coupled.b_ - legacy.b_ - coupling * desiredAcceleration).norm(), 1e-8);
  auto x = ocs2::vector_t::Zero(wbc.Columns()).eval();
  x.segment(6, 12) = desiredAcceleration;
  EXPECT_LT(((coupled.a_ * x - coupled.b_) -
             (legacy.a_ * x - legacy.b_)).norm(), 1e-8);
  EXPECT_LT((wbc.lastBaseVerticalJointAccelerationCoupling() -
             coupling.row(2).transpose()).norm(), 1e-12);
  // Effective base-z target, rather than raw momentum-task RHS, has the
  // same residual as the complete QP row.
  const double target = coupled.b_(2) - coupling.row(2).dot(x.segment(6, 12));
  EXPECT_NEAR((coupled.a_ * x - coupled.b_)(2), x(2) - target, 1e-10);
  wbc.resetInputHistory();
  const auto afterReset = wbc.BaseTask(state, input, measured);
  EXPECT_LT((afterReset.b_ - coupled.b_).norm(), 1e-12);
}
TEST_F(WbcContactBounds, RestartSeedsVelocityInsteadOfDifferentiatingAcrossEpochs) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = measured(5) = .34;
  input.tail(12).setConstant(.5);
  const auto first = wbc.BaseTask(state, input, measured);
  const auto next = wbc.BaseTask(state, input, measured);
  EXPECT_LT((first.b_ - next.b_).norm(), 1e-12);
  input.tail(12).setConstant(-.5);
  wbc.resetInputHistory();
  const auto restarted = wbc.BaseTask(state, input, measured);
  const auto seeded = wbc.BaseTask(state, input, measured);
  EXPECT_LT((restarted.b_ - seeded.b_).norm(), 1e-12);
}
TEST_F(WbcContactBounds, NominalHeightFeedbackIsBoundedAndDoesNotMoveDesiredState) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = measured(5) = .32;
  const auto nominal = wbc.BaseTask(state, input, measured);
  wbc.setNominalHeightFeedback(.34, .5);
  const auto corrected = wbc.BaseTask(state, input, measured);
  EXPECT_NEAR(corrected.b_(2) - nominal.b_(2), .5, 1e-12);
  EXPECT_DOUBLE_EQ(wbc.lastNominalHeightCorrection(), .5);
  EXPECT_DOUBLE_EQ(state(8), .32);
  wbc.setNominalHeightFeedback(.34, 0.);
  const auto disabled = wbc.BaseTask(state, input, measured);
  EXPECT_NEAR(disabled.b_(2), nominal.b_(2), 1e-12);
  EXPECT_THROW(wbc.setNominalHeightFeedback(.34, -1.), std::invalid_argument);
}
TEST_F(WbcContactBounds, StopHeightReferenceReplacesOnlyVerticalFeedback) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = .28;
  measured(5) = .30;
  measured(robot.info.generalizedCoordinatesNum + 5) = .02;
  wbc.setNominalHeightFeedback(.34, .5);
  const auto legacy = wbc.BaseTask(state, input, measured);
  EXPECT_DOUBLE_EQ(wbc.lastNominalHeightCorrection(), .5);

  wbc.setStanceHeightReference(std::make_pair(.30, .02));
  const auto seeded = wbc.BaseTask(state, input, measured);
  EXPECT_DOUBLE_EQ(wbc.lastNominalHeightCorrection(), 0.);
  EXPECT_NEAR(legacy.b_(2) - seeded.b_(2), 80. * (-.02) + 15. * (-.02) + .5, 1e-10);
  wbc.setStanceHeightReference(std::make_pair(.31, .05));
  const auto recovering = wbc.BaseTask(state, input, measured);
  EXPECT_NEAR(recovering.b_(2) - seeded.b_(2), 80. * .01 + 15. * .03, 1e-10);
  EXPECT_NEAR((recovering.b_.head(2) - legacy.b_.head(2)).norm(), 0., 1e-12);
  EXPECT_NEAR((recovering.b_.tail(3) - legacy.b_.tail(3)).norm(), 0., 1e-12);
  EXPECT_NEAR((recovering.a_ - legacy.a_).norm(), 0., 1e-12);
  EXPECT_DOUBLE_EQ(state(8), .28);

  wbc.setStanceHeightReference(std::nullopt);
  EXPECT_NEAR((wbc.BaseTask(state, input, measured).b_ - legacy.b_).norm(), 0., 1e-12);
}

TEST_F(WbcContactBounds, PlantedTrialBoundsHeightAndPitchAndClearsOnExit) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = .34;
  measured(1) = -.10;
  measured(5) = .28;
  const auto height = std::make_pair(.34, 0.);
  wbc.setStanceHeightReference(height);
  const auto ordinary = wbc.BaseTask(state, input, measured);
  wbc.setStanceHeightReference(height, 0., true);
  const auto trial = wbc.BaseTask(state, input, measured);
  auto delta = (trial.b_ - ordinary.b_).eval();
  EXPECT_NEAR(delta(2), .6, 1e-10);
  EXPECT_NEAR(delta(4), 1.2, 1e-10);
  delta(2) = delta(4) = 0.;
  EXPECT_NEAR(delta.norm(), 0., 1e-10);
  wbc.setStanceHeightReference(height);
  EXPECT_NEAR((wbc.BaseTask(state, input, measured).b_ - ordinary.b_).norm(), 0., 1e-10);
}

TEST_F(WbcContactBounds, MovingHeightRecoveryAddsBoundedUpwardFeedbackOnly) {
  auto state = ocs2::vector_t::Zero(robot.info.stateDim).eval();
  auto input = ocs2::vector_t::Zero(robot.info.inputDim).eval();
  auto measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum).eval();
  state(8) = .28;
  measured(5) = .30;
  wbc.setNominalHeightFeedback(.34, 2.);
  const auto nominal = wbc.BaseTask(state, input, measured);
  wbc.setStanceHeightReference(std::make_pair(.34, .05), 1.);
  const auto recovered = wbc.BaseTask(state, input, measured);
  EXPECT_DOUBLE_EQ(wbc.lastNominalHeightCorrection(), 3.);
  auto delta = recovered.b_ - nominal.b_;
  EXPECT_NEAR(delta(2), 1., 1e-12);
  EXPECT_NEAR(delta.head(2).norm() + delta.tail(3).norm(), 0., 1e-12);
  EXPECT_DOUBLE_EQ(state(8), .28);
  wbc.setStanceHeightReference(std::make_pair(.28, -.05), 1.);
  EXPECT_NEAR((wbc.BaseTask(state, input, measured).b_ - nominal.b_).norm(), 0., 1e-12);
}

TEST(StanceHeightRecovery, UsesMeasuredSeedAndConvergesWithinLimits) {
  StanceHeightRecovery recovery;
  constexpr double period = .004;
  constexpr double goal = .34;
  constexpr double maxSpeed = .08;
  constexpr double maxAcceleration = .5;
  EXPECT_FALSE(recovery.Advance(period, goal, maxSpeed, maxAcceleration));
  auto previous = recovery.Start(.26, -.17, true);
  ASSERT_TRUE(previous);
  EXPECT_DOUBLE_EQ(previous->position_m, .26);
  EXPECT_DOUBLE_EQ(previous->velocity_mps, -.17);
  for (int step = 0; step < 1000; ++step) {
    const auto next = recovery.Advance(period, goal, maxSpeed, maxAcceleration);
    ASSERT_TRUE(next);
    EXPECT_TRUE(next->anchor_confirmed_support);
    EXPECT_LE(std::abs(next->velocity_mps - previous->velocity_mps),
              maxAcceleration * period + 1e-12);
    EXPECT_NEAR(next->position_m - previous->position_m,
                .5 * (previous->velocity_mps + next->velocity_mps) * period, 1e-12);
    if (std::abs(previous->velocity_mps) <= maxSpeed) {
      EXPECT_LE(std::abs(next->velocity_mps), maxSpeed + 1e-12);
    }
    previous = next;
  }
  EXPECT_NEAR(previous->position_m, goal, 1e-5);
  EXPECT_NEAR(previous->velocity_mps, 0., 1e-5);
  recovery.Reset();
  EXPECT_FALSE(recovery.active());
  EXPECT_FALSE(recovery.Start(.26, 0.0)->anchor_confirmed_support);
}

TEST(StanceHeightRecovery, ForeAftErrorAloneNeedsCompletedTransferAndDwell) {
  StanceHeightRecovery recovery;
  for (const bool confirmed : {false, true}) {
    recovery.StartAfterParking(.34, 0., confirmed, false);
    EXPECT_EQ(recovery.Advance(.004, .34, .08, .6)->parked_four_support, confirmed);
    for (int i = 0; i < 37; ++i) recovery.ObserveParkedTilt(true, .0, .004, true);
    EXPECT_FALSE(recovery.Advance(.004, .34, .08, .6)->anchor_confirmed_support);
    recovery.ObserveParkedTilt(true, .0, .004, true);
    EXPECT_EQ(recovery.Advance(.004, .34, .08, .6)->anchor_confirmed_support, confirmed);
  }
}

TEST(StanceHeightRecovery, PersistentTiltRequiresConfirmedParkingAndStableStance) {
  StanceHeightRecovery recovery;
  const auto anchored = [&] { return recovery.Advance(.004, .34, .08, .6)->anchor_confirmed_support; };
  for (bool confirmed : {false, true}) {
    recovery.StartAfterParking(.338, 0., confirmed, false);
    for (int i = 0; i < 36; ++i) recovery.ObserveParkedTilt(true, .075, .004);
    EXPECT_FALSE(anchored());
    recovery.ObserveParkedTilt(true, .010, .004);
    for (int i = 0; i < 36; ++i) recovery.ObserveParkedTilt(true, .075, .004);
    EXPECT_FALSE(anchored());
    recovery.ObserveParkedTilt(false, .075, .004);
    recovery.ObserveParkedTilt(true, .075, .3);
    EXPECT_FALSE(anchored());
    for (int i = 0; i < 74; ++i) recovery.ObserveParkedTilt(true, .018, .004);
    EXPECT_FALSE(anchored());
    recovery.ObserveParkedTilt(true, .018, .004);
    EXPECT_EQ(anchored(), confirmed);
    for (int i = 0; i < 120; ++i) recovery.ObserveParkedTilt(true, .012, .004);
    EXPECT_EQ(anchored(), confirmed);
    for (int i = 0; i < 99; ++i) recovery.ObserveParkedTilt(true, .008, .004);
    EXPECT_EQ(anchored(), confirmed);
    recovery.ObserveParkedTilt(true, .008, .004);
    EXPECT_FALSE(anchored());
    recovery.ObserveReverseSag(true, true);
    for (int i = 0; i < 120; ++i) recovery.ObserveParkedTilt(true, 0., .004);
    EXPECT_EQ(anchored(), confirmed);
  }
  recovery.StartAfterParking(.31, 0., true, true);
  EXPECT_TRUE(anchored());
  recovery.StartAfterParking(.31, 0., false, true);
  EXPECT_FALSE(anchored());
}
}  // namespace
}  // namespace custom_dog_control

TEST(StanceCenter, InitialHandoffAndParkingHaveIndependentQualification) {
  custom_dog_control::StanceHeightRecovery recovery;
  recovery.AfterStandUp();
  for (int i = 0; i < 60; ++i) recovery.ObserveCenter(false, .05, .33, 0., .004);
  EXPECT_FALSE(recovery.active());
  for (int i = 0; i < 49; ++i) recovery.ObserveCenter(true, .035, .33, 0., .004);
  EXPECT_FALSE(recovery.active());
  recovery.ObserveCenter(true, .035, .33, 0., .004);
  auto initial = recovery.Advance(.004, .34, .08, .6);
  ASSERT_TRUE(initial && initial->anchor_confirmed_support);
  recovery.Reset();
  recovery.StartAfterParking(.33, 0., false, false);
  for (int i = 0; i < 70; ++i) recovery.ObserveCenter(true, .05, .33, 0., .004);
  EXPECT_FALSE(recovery.Advance(.004, .34, .08, .6)->anchor_confirmed_support);
  recovery.StartAfterParking(.33, 0., true, false);
  for (int i = 0; i < 38; ++i) recovery.ObserveCenter(true, -.035, .33, 0., .004);
  auto parked = recovery.Advance(.004, .34, .08, .6);
  ASSERT_TRUE(parked && parked->anchor_confirmed_support);
  EXPECT_NE(parked->episode, initial->episode);
}
