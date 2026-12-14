#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/model/StaticSupport.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/model.hpp>
using namespace custom_dog_control;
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
    EXPECT_NEAR(foot.x(), i < 2 ? 0.185 : -0.185, 1e-8);
    EXPECT_NEAR(foot.y(), i % 2 ? 0.13915 : -0.13915, 1e-8);
    EXPECT_NEAR(foot.z(), 0.026, 1e-8);
  }
  const auto stance =
      CheckStaticSupport(robot, q, {true, true, true, true}, 0.5, 0.026);
  ASSERT_TRUE(stance.feasible);
  EXPECT_LT(stance.residual, 1e-5);
  // Minimum-norm solution in FR, FL, RR, RL order for this battery and base COM.
  constexpr std::array<double, 4> normal{35.2133, 35.5091, 38.8016, 39.0974};
  for (size_t leg = 0; leg < normal.size(); ++leg) {
    EXPECT_NEAR(stance.forces(3 * leg + 2), normal[leg], 0.01);
  }
}
