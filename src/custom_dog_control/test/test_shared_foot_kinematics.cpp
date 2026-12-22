#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_core/misc/LoadData.h>

#include "custom_dog_control/nmpc/ModelCache.hpp"
#include "legged_interface/LeggedInterface.h"
#include "legged_interface/LeggedRobotPreComputation.h"
#include "legged_interface/constraint/LeggedSelfCollisionConstraint.h"

namespace {

using namespace ocs2;
using namespace ocs2::legged_robot;

constexpr char kTask[] = CUSTOM_DOG_CONTROL_NMPC_TASK_FILE;
constexpr char kReference[] = CUSTOM_DOG_CONTROL_NMPC_REFERENCE_FILE;
constexpr char kUrdf[] = CUSTOM_DOG_CONTROL_CANONICAL_URDF;
constexpr double kSwingGain = 3.0;
constexpr auto kApproximationRequest =
    Request::Cost + Request::Constraint + Request::SoftConstraint + Request::Approximation;

class TestLeggedModel final : public legged::LeggedInterface {
 public:
  TestLeggedModel() : LeggedInterface(kTask, kUrdf, kReference, true) {
    setupModel(kTask, kUrdf, kReference, false);
    initialState_.resize(centroidalModelInfo_.stateDim);
    loadData::loadEigenMatrix(kTask, "initialState", initialState_);
    const char* cache = std::getenv("CUSTOM_DOG_CPPAD_CACHE_DIR");
    modelSettings_.modelFolderCppAd = custom_dog_control::ModelCacheDirectory(
        cache && *cache ? cache : modelSettings_.modelFolderCppAd, kUrdf, kTask, kReference);
    modelSettings_.recompileLibrariesCppAd = false;
  }

  bool HasLegacyModels() const {
    // The unconditional test uses finite differences. When the pinned oracle
    // models are available, compare them without triggering cold C++ generation.
    for (const auto& foot : modelSettings_.contactNames3DoF) {
      for (const char* kind : {"position", "velocity", "orientation"}) {
        const std::string name = foot + "_" + kind;
        const auto library = std::filesystem::path(modelSettings_.modelFolderCppAd) /
            name / "cppad_generated" / (name + "_lib.so");
        if (!std::filesystem::is_regular_file(library)) return false;
      }
    }
    return true;
  }

  std::unique_ptr<EndEffectorKinematics<scalar_t>> LegacyFoot(size_t index) {
    const auto& name = modelSettings_.contactNames3DoF.at(index);
    return getEeKinematicsPtr({name}, name);
  }

  legged::LeggedSelfCollisionConstraint Collision() {
    // Load the actual collision pairs using the production configuration.
    getSelfCollisionConstraint(getPinocchioInterface(), kTask, "selfCollision", false);
    return legged::LeggedSelfCollisionConstraint(
        CentroidalModelPinocchioMapping(centroidalModelInfo_), getGeometryInterface(), 0.02);
  }
};

struct Sample {
  double time;
  vector_t state;
  vector_t input;
};

Sample MakeSample(const TestLeggedModel& model, int index) {
  Sample sample{0.1 + 0.2 * index, model.getInitialState(),
                vector_t::Zero(model.getCentroidalModelInfo().inputDim)};
  if (index == 0) return sample;
  const double phase = static_cast<double>(index);
  for (Eigen::Index col = 0; col < sample.state.size(); ++col) {
    sample.state(col) += 0.13 * std::sin(phase + 0.7 * col);
  }
  for (Eigen::Index col = 0; col < sample.input.size(); ++col) {
    sample.input(col) = 0.7 * std::cos(phase + 0.4 * col);
  }
  return sample;
}

template <typename Left, typename Right>
void ExpectNear(const Eigen::MatrixBase<Left>& actual, const Eigen::MatrixBase<Right>& expected,
                double tolerance) {
  ASSERT_EQ(actual.rows(), expected.rows());
  ASSERT_EQ(actual.cols(), expected.cols());
  ASSERT_TRUE(actual.allFinite());
  ASSERT_TRUE(expected.allFinite());
  Eigen::Index row = 0;
  Eigen::Index col = 0;
  const double largest = (actual - expected).cwiseAbs().maxCoeff(&row, &col);
  EXPECT_LE(largest, tolerance) << "at (" << row << ", " << col
                               << ") actual=" << actual(row, col) << " reference=" << expected(row, col);
}

// Independent value-only path used for the central-difference reference.
vector_t EvaluateFeet(PinocchioInterface& pin, CentroidalModelPinocchioMapping& mapping,
                      const CentroidalModelInfo& info, const vector_t& state, const vector_t& input) {
  const auto q = mapping.getPinocchioJointPosition(state);
  updateCentroidalDynamics(pin, info, q);
  const auto v = mapping.getPinocchioJointVelocity(state, input);
  const auto& model = pin.getModel();
  auto& data = pin.getData();
  pinocchio::forwardKinematics(model, data, q, v);
  pinocchio::updateFramePlacements(model, data);
  vector_t values(6 * info.numThreeDofContacts);
  for (size_t foot = 0; foot < info.numThreeDofContacts; ++foot) {
    const auto frame = info.endEffectorFrameIndices[foot];
    values.segment<3>(6 * foot) = data.oMf[frame].translation();
    values.segment<3>(6 * foot + 3) = pinocchio::getFrameVelocity(
        model, data, frame, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED).linear();
  }
  return values;
}

class SharedFootKinematics : public ::testing::Test {
 protected:
  SharedFootKinematics()
      : planner_({}, model_.getCentroidalModelInfo().numThreeDofContacts),
        shared_(model_.getPinocchioInterface(), model_.getCentroidalModelInfo(), planner_, kSwingGain, true),
        legacy_(model_.getPinocchioInterface(), model_.getCentroidalModelInfo(), planner_, kSwingGain) {
    planner_.update(ModeSchedule({0.2, 0.4, 0.6, 0.8}, {15, 9, 6, 9, 15}), 0.026);
  }

  TestLeggedModel model_;
  SwingTrajectoryPlanner planner_;
  LeggedRobotPreComputation shared_;
  LeggedRobotPreComputation legacy_;
};

TEST_F(SharedFootKinematics, AnalyticDerivativesAndCollisionMatchTheirReferences) {
  constexpr double delta = 1e-6;
  constexpr double derivativeTolerance = 2e-8;
  const auto& info = model_.getCentroidalModelInfo();
  auto referencePin = model_.getPinocchioInterface();
  CentroidalModelPinocchioMapping referenceMapping(info);
  referenceMapping.setPinocchioInterface(referencePin);
  const auto collision = model_.Collision();
  ASSERT_GT(collision.getNumConstraints(0.1), 0u);
  for (int index = 0; index < 4; ++index) {
    SCOPED_TRACE(index);
    const auto sample = MakeSample(model_, index);
    shared_.request(kApproximationRequest, sample.time, sample.state, sample.input);
    legacy_.request(kApproximationRequest, sample.time, sample.state, sample.input);
    ASSERT_TRUE(shared_.hasFootKinematics(true));
    EXPECT_FALSE(legacy_.hasFootKinematics(false));
    const auto calc = [&](const vector_t& x, const vector_t& u) {
      return EvaluateFeet(referencePin, referenceMapping, info, x, u);
    };
    const vector_t value = calc(sample.state, sample.input);
    matrix_t numericDfdx(value.size(), sample.state.size());
    matrix_t numericDfdu(value.size(), sample.input.size());
    for (Eigen::Index col = 0; col < sample.state.size(); ++col) {
      vector_t plus = sample.state, minus = sample.state;
      plus(col) += delta;
      minus(col) -= delta;
      numericDfdx.col(col) = (calc(plus, sample.input) - calc(minus, sample.input)) / (2.0 * delta);
    }
    for (Eigen::Index col = 0; col < sample.input.size(); ++col) {
      vector_t plus = sample.input, minus = sample.input;
      plus(col) += delta;
      minus(col) -= delta;
      numericDfdu.col(col) = (calc(sample.state, plus) - calc(sample.state, minus)) / (2.0 * delta);
    }
    for (size_t foot = 0; foot < info.numThreeDofContacts; ++foot) {
      SCOPED_TRACE(foot);
      const auto& saved = shared_.getFootKinematics(foot);
      ExpectNear(saved.position, value.segment<3>(6 * foot), 1e-12);
      ExpectNear(saved.velocity, value.segment<3>(6 * foot + 3), 1e-12);
      ExpectNear(saved.positionDfdx, numericDfdx.middleRows<3>(6 * foot), derivativeTolerance);
      ExpectNear(saved.velocityDfdx, numericDfdx.middleRows<3>(6 * foot + 3), derivativeTolerance);
      ExpectNear(saved.velocityDfdu, numericDfdu.middleRows<3>(6 * foot + 3), derivativeTolerance);
    }
    const auto sharedCollision = collision.getLinearApproximation(sample.time, sample.state, shared_);
    const auto legacyCollision = collision.getLinearApproximation(sample.time, sample.state, legacy_);
    ExpectNear(sharedCollision.f, legacyCollision.f, 1e-12);
    ExpectNear(sharedCollision.dfdx, legacyCollision.dfdx, 1e-12);
  }
}

TEST_F(SharedFootKinematics, CachedStanceAndSwingConstraintsMatchCppAd) {
  if (!model_.HasLegacyModels()) {
    GTEST_SKIP() << "Pinned per-foot CppAD cache is cold";
  }
  const auto& info = model_.getCentroidalModelInfo();
  for (size_t foot = 0; foot < info.numThreeDofContacts; ++foot) {
    SCOPED_TRACE(foot);
    const auto cppad = model_.LegacyFoot(foot);
    for (int index = 0; index < 4; ++index) {
      SCOPED_TRACE(index);
      const auto sample = MakeSample(model_, index);
      shared_.request(kApproximationRequest, sample.time, sample.state, sample.input);
      legacy_.request(kApproximationRequest, sample.time, sample.state, sample.input);
      const auto check = [&](size_t rows, const EndEffectorLinearConstraint::Config& config) {
        const EndEffectorLinearConstraint sharedConstraint(nullptr, foot, rows, config);
        const EndEffectorLinearConstraint cppadConstraint(*cppad, rows, config);
        const auto sharedValue = sharedConstraint.getValue(sample.time, sample.state, sample.input, shared_);
        const auto cppadValue = cppadConstraint.getValue(sample.time, sample.state, sample.input, legacy_);
        const auto sharedApprox =
            sharedConstraint.getLinearApproximation(sample.time, sample.state, sample.input, shared_);
        const auto cppadApprox =
            cppadConstraint.getLinearApproximation(sample.time, sample.state, sample.input, legacy_);
        ExpectNear(sharedValue, cppadValue, 1e-12);
        ExpectNear(sharedApprox.f, cppadApprox.f, 1e-12);
        ExpectNear(sharedApprox.dfdx, cppadApprox.dfdx, 1e-10);
        ExpectNear(sharedApprox.dfdu, cppadApprox.dfdu, 1e-10);
      };
      check(3, {vector3_t::Zero(), matrix_t(), matrix_t::Identity(3, 3)});
      check(1, shared_.getEeNormalVelocityConstraintConfigs().at(foot));
    }
  }
}

TEST_F(SharedFootKinematics, ValueRequestsAndWorkerClonesHaveIndependentValidity) {
  const auto sample = MakeSample(model_, 0);
  shared_.request(kApproximationRequest, sample.time, sample.state, sample.input);
  ASSERT_TRUE(shared_.hasFootKinematics(true));
  const vector3_t position = shared_.getFootKinematics(0).position;
  std::unique_ptr<LeggedRobotPreComputation> clone(shared_.clone());
  EXPECT_FALSE(clone->hasFootKinematics(false));
  const auto next = MakeSample(model_, 1);
  clone->request(Request::Constraint, next.time, next.state, next.input);
  ASSERT_TRUE(clone->hasFootKinematics(false));
  EXPECT_FALSE(clone->hasFootKinematics(true));
  EXPECT_GT((clone->getFootKinematics(0).position - position).norm(), 1e-3);
  ExpectNear(shared_.getFootKinematics(0).position, position, 1e-12);
  EXPECT_TRUE(shared_.hasFootKinematics(true));
  clone->requestPreJump(Request::Constraint, next.time, next.state);
  EXPECT_FALSE(clone->hasFootKinematics(false));
  shared_.requestFinal(Request::Constraint, sample.time, sample.state);
  EXPECT_FALSE(shared_.hasFootKinematics(false));
}

}  // namespace
