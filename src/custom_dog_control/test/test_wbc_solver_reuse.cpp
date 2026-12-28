#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <limits>

#include <legged_wbc/WeightedWbc.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <pinocchio/multibody/model.hpp>

#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/model/RobotModel.hpp"

namespace custom_dog_control {
namespace {
class ReuseProbe final : public legged::WeightedWbc {
 public:
  using legged::WeightedWbc::WeightedWbc;
  enum class Injection { kNone, kImpossible, kNaN };
  Injection injection{Injection::kNone};
  ocs2::matrix_t last_h, last_a;
  ocs2::vector_t last_g;

 protected:
  legged::Task formulateConstraints() override {
    auto task = WeightedWbc::formulateConstraints();
    if (injection == Injection::kImpossible) {
      // Keep both layout and dimensions: one variable cannot equal 0 and 1.
      // This exercises a real hot attempt and the bounded cold retry.
      task.a_.topRows(2).setZero();
      task.a_(0, 0) = task.a_(1, 0) = 1.0;
      task.b_(0) = 0.0;
      task.b_(1) = 1.0;
    }
    last_a.resize(task.a_.rows() + task.d_.rows(), task.a_.cols());
    last_a << task.a_, task.d_;
    return task;
  }

  legged::Task formulateWeightedTasks(const ocs2::vector_t& state,
                                      const ocs2::vector_t& input,
                                      ocs2::scalar_t period) override {
    auto task = WeightedWbc::formulateWeightedTasks(state, input, period);
    last_h = task.a_.transpose() * task.a_;
    last_g = -task.a_.transpose() * task.b_;
    if (injection == Injection::kNaN) {
      task.a_(0, 0) = std::numeric_limits<double>::quiet_NaN();
    }
    return task;
  }
};

class WbcSolverReuse : public ::testing::Test {
 protected:
  RobotModel robot{CUSTOM_DOG_CONTROL_CANONICAL_URDF, {}};
  ocs2::CentroidalModelPinocchioMapping mapping{robot.info};
  ocs2::PinocchioEndEffectorKinematics kinematics{
      robot.pin, mapping, {"FR_foot", "FL_foot", "RR_foot", "RL_foot"}};
  ReuseProbe cold{robot.pin, robot.info, kinematics};
  ReuseProbe reused{robot.pin, robot.info, kinematics};
  ocs2::vector_t state = ocs2::vector_t::Zero(robot.info.stateDim);
  ocs2::vector_t input = ocs2::vector_t::Zero(robot.info.inputDim);
  ocs2::vector_t measured = ocs2::vector_t::Zero(2 * robot.info.generalizedCoordinatesNum);
  double maxPhysicalDifference{}, maxTorqueDifference{}, maxObjectiveRelativeDifference{};

  void SetUp() override {
    cold.loadTasksSetting(CUSTOM_DOG_CONTROL_WBC_TASK_FILE, false);
    reused.loadTasksSetting(CUSTOM_DOG_CONTROL_WBC_TASK_FILE, false);
    reused.setSolverReuseEnabled(true);
    state(8) = measured(5) = kDefaultNominalHeightM;
    const auto& model = robot.pin.getModel();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto id = model.getJointId(std::string(kJointNames[i]));
      // Centroidal state starts with six momentum components before q.
      state(6 + model.joints[id].idx_q()) = kDefaultNominalJointPositions[i];
    }
    measured.segment(6, 12) = state.tail(12);
    SetForces(15);
  }

  void TearDown() override {
    // Other components of a semidefinite QP need not have a unique minimiser.
    // Record their difference without imposing artificial uniqueness.
    const auto record = [this](const char* name, double value) {
      std::ostringstream text;
      text << std::setprecision(17) << value;
      RecordProperty(name, text.str());
    };
    record("max_physical_solution_abs_difference", maxPhysicalDifference);
    record("max_torque_abs_difference_nm", maxTorqueDifference);
    record("max_objective_relative_difference", maxObjectiveRelativeDifference);
  }

  void SetForces(std::size_t mode) {
    const auto contact = ocs2::legged_robot::modeNumber2StanceLeg(mode);
    const auto count = std::count(contact.begin(), contact.end(), true);
    input.head(12).setZero();
    for (std::size_t i = 0; i < contact.size(); ++i) {
      if (contact[i]) input(3 * i + 2) = robot.info.robotMass * 9.81 / count;
    }
  }

  ::testing::AssertionResult Compare(std::size_t mode) {
    const auto reference = cold.update(state, input, measured, mode, .002);
    const auto candidate = reused.update(state, input, measured, mode, .002);
    const auto& a = cold.lastSolverMetrics();
    const auto& b = reused.lastSolverMetrics();
    if (!cold.lastSolverSucceeded() || !reused.lastSolverSucceeded() ||
        a.failed || b.failed || !reference.allFinite() || !candidate.allFinite() ||
        reference.size() != candidate.size() || reference.size() < 12) {
      return ::testing::AssertionFailure()
          << "cold/hot solve failed: cold status=" << a.status << " reused status=" << b.status
          << " hot_status=" << b.hot_status << " cold_retry=" << b.cold_retry
          << " residuals=" << cold.lastEqualityResidual() << ',' << cold.lastInequalityViolation()
          << " / " << reused.lastEqualityResidual() << ',' << reused.lastInequalityViolation();
    }
    if (cold.lastEqualityResidual() > 1e-3 || reused.lastEqualityResidual() > 1e-3 ||
        cold.lastInequalityViolation() > 1e-4 || reused.lastInequalityViolation() > 1e-4) {
      return ::testing::AssertionFailure() << "existing production residual thresholds exceeded";
    }
    const double physicalDifference = (reference - candidate).lpNorm<Eigen::Infinity>();
    const double torqueDifference = (reference.tail(12) - candidate.tail(12)).lpNorm<Eigen::Infinity>();
    const double objectiveRelativeDifference = std::abs(a.objective - b.objective) /
        std::max({1.0, std::abs(a.objective), std::abs(b.objective)});
    maxPhysicalDifference = std::max(maxPhysicalDifference, physicalDifference);
    maxTorqueDifference = std::max(maxTorqueDifference, torqueDifference);
    maxObjectiveRelativeDifference = std::max(maxObjectiveRelativeDifference, objectiveRelativeDifference);
    if (!std::isfinite(objectiveRelativeDifference) || objectiveRelativeDifference > 1e-5 ||
        torqueDifference > 1e-3) {
      return ::testing::AssertionFailure()
          << "same-QP difference: objective_relative=" << objectiveRelativeDifference
          << " (limit 1e-5), torque_abs_nm=" << torqueDifference
          << " (limit 1e-3), physical_abs=" << physicalDifference
          << " cold_objective=" << a.objective << " reused_objective=" << b.objective;
    }
    return ::testing::AssertionSuccess();
  }
};

TEST_F(WbcSolverReuse, DefaultIsColdAndIdenticalInputUsesHotStarts) {
  EXPECT_FALSE(cold.solverReuseEnabled());
  for (int i = 0; i < 40; ++i) {
    SCOPED_TRACE(i);
    ASSERT_TRUE(Compare(15));
    EXPECT_TRUE(cold.lastSolverMetrics().cold_start);
    EXPECT_FALSE(cold.lastSolverMetrics().hot_start);
    EXPECT_EQ(reused.lastSolverMetrics().hot_start, i > 0);
    EXPECT_EQ(reused.lastSolverMetrics().cold_start, i == 0);
    EXPECT_FALSE(reused.lastSolverMetrics().cold_retry);
  }
}

TEST_F(WbcSolverReuse, ParkingProbeAddsOnlyNormalTrackingAndKeepsHardConstraints) {
  SetForces(7);
  input(2) = 5.;
  input(8) -= input(2);
  auto bounds = ocs2::vector_t::Constant(4, std::numeric_limits<double>::infinity()).eval();
  bounds(0) = input(2);
  for (auto* solver : {&cold, &reused}) {
    solver->setContactNormalForceUpperBounds(bounds);
    solver->setContactMotionWeights({.05, 1., 1., 1.});
  }
  reused.setStopProbeLeg(0);
  const auto baseline = cold.update(state, input, measured, 15, .004);
  const auto retested = reused.update(state, input, measured, 15, .004);
  ASSERT_TRUE(cold.lastSolverSucceeded());
  ASSERT_TRUE(reused.lastSolverSucceeded());
  EXPECT_EQ((cold.last_a - reused.last_a).norm(), 0.);
  auto costDelta = (reused.last_h - cold.last_h).eval();
  const auto normal = robot.info.generalizedCoordinatesNum + 2;
  EXPECT_GT(costDelta(normal, normal), .99);
  costDelta(normal, normal) = 0.;
  EXPECT_LE(costDelta.norm(), 1e-10);
  EXPECT_GE(retested(normal), baseline(normal) - 1e-8);
  EXPECT_LE(retested(normal), bounds(0) + 1e-6);
  EXPECT_GE(retested(normal), 0.);
  EXPECT_THROW(reused.setStopProbeLeg(4), std::invalid_argument);
  reused.setStopProbeLeg(std::nullopt);
  EXPECT_TRUE(Compare(15));
}

TEST_F(WbcSolverReuse, NormalWeightChangesOnlySupportZAndPreservesProbeAndCap) {
  SetForces(6);  // FL and RR support. The RR parking probe already has weight 1.
  auto bounds = ocs2::vector_t::Constant(4, std::numeric_limits<double>::infinity()).eval();
  bounds(1) = input(5) * .75;
  cold.setContactNormalForceUpperBounds(bounds);
  cold.setContactMotionWeights({1., 1., .05, 1.});
  cold.setStopProbeLeg(2);
  const auto baseline = cold.update(state, input, measured, 6, .004);
  ASSERT_TRUE(cold.lastSolverSucceeded());
  const auto constraints = cold.last_a;
  const auto h = cold.last_h;
  const auto g = cold.last_g;
  cold.setContactNormalForceWeight(.1);
  const auto candidate = cold.update(state, input, measured, 6, .004);
  ASSERT_TRUE(cold.lastSolverSucceeded());
  const Eigen::Index z = robot.info.generalizedCoordinatesNum + 5;
  EXPECT_GE(candidate(z), -1e-6);
  EXPECT_LE(candidate(z), bounds(1) + 1e-6);
  EXPECT_EQ((cold.last_a - constraints).norm(), 0.);
  auto dh = (cold.last_h - h).eval();
  auto dg = (cold.last_g - g).eval();
  EXPECT_NEAR(dh(z, z), .1 * .1 - .01 * .01, 1e-10);
  EXPECT_NEAR(dg(z), -dh(z, z) * input(5), 1e-10);
  dh(z, z) = dg(z) = 0.;
  EXPECT_LT(dh.norm(), 1e-10);
  EXPECT_LT(dg.norm(), 1e-10);
  EXPECT_THROW(cold.setContactNormalForceWeight(-.5), std::invalid_argument);
  EXPECT_THROW(cold.setContactNormalForceWeight(std::numeric_limits<double>::infinity()), std::invalid_argument);
  cold.setContactNormalForceWeight(-1.);
  EXPECT_LT((cold.update(state, input, measured, 6, .004) - baseline).norm(), 1e-5);
}

TEST_F(WbcSolverReuse, ForceRateIsSoftRespectsSupportCapsAndCanBeCleared) {
  SetForces(6);
  auto bounds = ocs2::vector_t::Constant(4, std::numeric_limits<double>::infinity()).eval();
  bounds(1) = input(5)*.75;
  cold.setContactNormalForceUpperBounds(bounds);
  const auto baseline = cold.update(state, input, measured, 6, .004);
  ASSERT_TRUE(cold.lastSolverSucceeded());
  const auto constraints = cold.last_a;
  std::array<double,12> previous{};
  previous[5] = 150.;
  previous[2] = 150.;  // FR is in swing and must remain unloaded.
  cold.setContactForceRate(previous, .4);
  const auto result = cold.update(state, input, measured, 6, .004);
  ASSERT_TRUE(cold.lastSolverSucceeded());
  const auto offset = robot.info.generalizedCoordinatesNum;
  EXPECT_LE(result(offset+5), bounds(1)+1e-6);
  EXPECT_NEAR(result(offset+2), 0., 1e-6);
  EXPECT_LT(result.segment(offset,12).squaredNorm()-300.*result(offset+5),
            baseline.segment(offset,12).squaredNorm()-300.*baseline(offset+5));
  EXPECT_EQ((cold.last_a - constraints).norm(), 0.);
  EXPECT_THROW(cold.setContactForceRate(previous, -1.), std::invalid_argument);
  cold.setContactForceRate(previous, 0.);
  EXPECT_LT((cold.update(state, input, measured, 6, .004)-baseline).norm(), 1e-5);
}

TEST_F(WbcSolverReuse, SupportTorqueContinuityChangesOnlySelectedSoftRows) {
  SetForces(6);
  std::array<bool, 12> support{};
  std::array<double, 12> previous{};
  support[11] = true;
  previous[11] = 5.;
  const auto reference = cold.update(state, input, measured, 6, .004);
  const auto constraints = cold.last_a;
  const auto cost = cold.last_h;
  cold.setSupportTorqueContinuity(support, previous, 2.);
  const auto candidate = cold.update(state, input, measured, 6, .004);
  ASSERT_TRUE(cold.lastSolverSucceeded());
  EXPECT_LT(cold.lastEqualityResidual(), 1e-3);
  EXPECT_LT(cold.lastInequalityViolation(), 1e-4);
  EXPECT_EQ((cold.last_a - constraints).norm(), 0.);
  auto delta = (cold.last_h - cost).eval();
  const auto index = reference.size() - 1;
  EXPECT_NEAR(delta(index, index), 4., 1e-10);
  delta(index, index) = 0.;
  EXPECT_LT(delta.norm(), 1e-10);
  EXPECT_LE(std::abs(candidate[index] - previous[11]), std::abs(reference[index] - previous[11]) + 1e-6);
  cold.setSupportTorqueContinuity(support, previous, 0.);
  EXPECT_LT((cold.update(state, input, measured, 6, .004) - reference).norm(), 1e-5);
}

TEST_F(WbcSolverReuse, ChangingPoseVelocityAndDesiredInputUpdatesBothMatrices) {
  SetForces(9);
  const auto nominal = state.tail(12).eval();
  ocs2::matrix_t initialH, initialA;
  for (int i = 0; i < 80; ++i) {
    SCOPED_TRACE(i);
    const double phase = .07 * i;
    measured(0) = .003 * std::sin(phase);
    measured(1) = .002 * std::cos(phase);
    measured(2) = -.002 * std::sin(.8 * phase);
    measured(5) = .34 + .001 * std::sin(phase);
    state(9) = .001 * std::sin(.4 * phase);
    state(10) = -.001 * std::cos(.6 * phase);
    for (int j = 0; j < 12; ++j) {
      const double jointPhase = phase + .1 * j;
      measured(6 + j) = nominal(j) + .001 * std::sin(jointPhase);
      measured(robot.info.generalizedCoordinatesNum + 6 + j) = .003 * std::cos(jointPhase);
      state(12 + j) = nominal(j) + .0005 * std::cos(jointPhase);
      input(12 + j) = .001 * std::sin(jointPhase);
    }
    measured(robot.info.generalizedCoordinatesNum + 1) = .002 * std::cos(phase);
    measured(robot.info.generalizedCoordinatesNum + 3) = .003 * std::sin(phase);
    ASSERT_TRUE(Compare(9));
    EXPECT_EQ(reused.lastSolverMetrics().hot_start, i > 0);
    if (i == 0) { initialH = reused.last_h; initialA = reused.last_a; }
  }
  EXPECT_GT((reused.last_h - initialH).norm(), 1e-7);
  EXPECT_GT((reused.last_a - initialA).norm(), 1e-7);
}

TEST_F(WbcSolverReuse, ContactTransitionsResetEvenWhenContactCountIsUnchanged) {
  bool first = true;
  for (const std::size_t mode : {15u, 9u, 6u, 15u}) {
    SCOPED_TRACE(mode);
    SetForces(mode);
    ASSERT_TRUE(Compare(mode));
    EXPECT_TRUE(reused.lastSolverMetrics().cold_start);
    EXPECT_FALSE(reused.lastSolverMetrics().hot_start);
    if (!first) {
      EXPECT_NE(reused.lastSolverMetrics().reset_reasons & legged::WeightedWbc::kContactChanged, 0u);
    }
    ASSERT_TRUE(Compare(mode));
    EXPECT_TRUE(reused.lastSolverMetrics().hot_start);
    first = false;
  }
}

TEST_F(WbcSolverReuse, SameCountNormalBoundMaskChangeResetsConstraintLayout) {
  auto bounds = ocs2::vector_t::Constant(4, std::numeric_limits<double>::infinity()).eval();
  bounds(0) = 200.0;
  cold.setContactNormalForceUpperBounds(bounds);
  reused.setContactNormalForceUpperBounds(bounds);
  ASSERT_TRUE(Compare(15));
  ASSERT_TRUE(Compare(15));
  ASSERT_TRUE(reused.lastSolverMetrics().hot_start);
  bounds(0) = std::numeric_limits<double>::infinity();
  bounds(1) = 200.0;
  cold.setContactNormalForceUpperBounds(bounds);
  reused.setContactNormalForceUpperBounds(bounds);
  ASSERT_TRUE(Compare(15));
  EXPECT_TRUE(reused.lastSolverMetrics().cold_start);
  EXPECT_FALSE(reused.lastSolverMetrics().hot_start);
  EXPECT_NE(reused.lastSolverMetrics().reset_reasons & legged::WeightedWbc::kLayoutChanged, 0u);
  ASSERT_TRUE(Compare(15));
  EXPECT_TRUE(reused.lastSolverMetrics().hot_start);
}

TEST_F(WbcSolverReuse, InputHistoryResetInvalidatesReuseThroughDerivedAndBaseCalls) {
  ASSERT_TRUE(Compare(15));
  ASSERT_TRUE(Compare(15));
  input.tail(12).setConstant(.03);
  cold.resetInputHistory();
  reused.resetInputHistory();
  ASSERT_TRUE(Compare(15));
  EXPECT_TRUE(reused.lastSolverMetrics().cold_start);
  EXPECT_FALSE(reused.lastSolverMetrics().hot_start);
  EXPECT_NE(reused.lastSolverMetrics().reset_reasons & legged::WeightedWbc::kInputHistoryReset, 0u);
  ASSERT_TRUE(Compare(15));
  input.tail(12).setConstant(-.03);
  static_cast<legged::WbcBase&>(cold).resetInputHistory();
  static_cast<legged::WbcBase&>(reused).resetInputHistory();
  ASSERT_TRUE(Compare(15));
  EXPECT_TRUE(reused.lastSolverMetrics().cold_start);
  EXPECT_FALSE(reused.lastSolverMetrics().hot_start);
  EXPECT_NE(reused.lastSolverMetrics().reset_reasons & legged::WeightedWbc::kInputHistoryReset, 0u);
}

TEST_F(WbcSolverReuse, ImpossibleHotUpdateRetriesOnceAndNeverReturnsOldTorque) {
  ASSERT_TRUE(Compare(15));
  ASSERT_TRUE(Compare(15));
  reused.injection = ReuseProbe::Injection::kImpossible;
  const auto rejected = reused.update(state, input, measured, 15, .002);
  const auto metrics = reused.lastSolverMetrics();
  EXPECT_TRUE(metrics.hot_start);
  EXPECT_TRUE(metrics.hot_failed);
  EXPECT_TRUE(metrics.cold_retry);
  EXPECT_TRUE(metrics.cold_start);
  EXPECT_TRUE(metrics.failed);
  EXPECT_LE(metrics.hot_n_wsr, 100);
  EXPECT_LE(metrics.cold_n_wsr, 100);
  EXPECT_FALSE(reused.lastSolverSucceeded());
  EXPECT_TRUE(rejected.allFinite());
  EXPECT_DOUBLE_EQ(rejected.norm(), 0.0);
  reused.injection = ReuseProbe::Injection::kNone;
  ASSERT_TRUE(Compare(15));
  EXPECT_TRUE(reused.lastSolverMetrics().cold_start);
  EXPECT_FALSE(reused.lastSolverMetrics().hot_start);
}

TEST_F(WbcSolverReuse, NonfiniteTaskRejectsBeforeSolveAndRecoversCold) {
  ASSERT_TRUE(Compare(15));
  ASSERT_TRUE(Compare(15));
  reused.injection = ReuseProbe::Injection::kNaN;
  const auto rejected = reused.update(state, input, measured, 15, .002);
  EXPECT_TRUE(reused.lastSolverMetrics().failed);
  EXPECT_TRUE(reused.lastSolverMetrics().validation_failed);
  EXPECT_FALSE(reused.lastSolverMetrics().hot_start);
  EXPECT_FALSE(reused.lastSolverMetrics().cold_start);
  EXPECT_FALSE(reused.lastSolverSucceeded());
  EXPECT_TRUE(rejected.allFinite());
  EXPECT_DOUBLE_EQ(rejected.norm(), 0.0);
  reused.injection = ReuseProbe::Injection::kNone;
  ASSERT_TRUE(Compare(15));
  EXPECT_TRUE(reused.lastSolverMetrics().cold_start);
  EXPECT_FALSE(reused.lastSolverMetrics().hot_start);
}
}  // namespace
}  // namespace custom_dog_control
