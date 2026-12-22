/******************************************************************************
Copyright (c) 2020, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

 * Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

 * Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include <pinocchio/fwd.hpp>

#include <pinocchio/algorithm/frames-derivatives.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_robotic_tools/common/AngularVelocityMapping.h>
#include <ocs2_robotic_tools/common/SkewSymmetricMatrix.h>
#include "legged_interface/LeggedRobotPreComputation.h"
#include "legged_interface/SwingReferenceSettings.h"

namespace ocs2 {
namespace legged_robot {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
LeggedRobotPreComputation::LeggedRobotPreComputation(PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                                                     const SwingTrajectoryPlanner& swingTrajectoryPlanner,
                                                     scalar_t swingPositionErrorGain, bool useSharedFootKinematics)
    : pinocchioInterface_(std::move(pinocchioInterface)),
      info_(std::move(info)),
      swingTrajectoryPlannerPtr_(&swingTrajectoryPlanner),
      mappingPtr_(new CentroidalModelPinocchioMapping(info_)),
      swingPositionErrorGain_(swingPositionErrorGain),
      useSharedFootKinematics_(useSharedFootKinematics) {
  // Validate even when the first precomputation request is not a constraint request.
  makeSwingNormalVelocityConstraintConfig(0.0, 0.0, swingPositionErrorGain_);
  eeNormalVelConConfigs_.resize(info_.numThreeDofContacts);
  mappingPtr_->setPinocchioInterface(pinocchioInterface_);
  initializeFootKinematics();
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
LeggedRobotPreComputation::LeggedRobotPreComputation(const LeggedRobotPreComputation& rhs)
    : pinocchioInterface_(rhs.pinocchioInterface_),
      info_(rhs.info_),
      swingTrajectoryPlannerPtr_(rhs.swingTrajectoryPlannerPtr_),
      mappingPtr_(rhs.mappingPtr_->clone()),
      swingPositionErrorGain_(rhs.swingPositionErrorGain_),
      useSharedFootKinematics_(rhs.useSharedFootKinematics_) {
  eeNormalVelConConfigs_.resize(rhs.eeNormalVelConConfigs_.size());
  mappingPtr_->setPinocchioInterface(pinocchioInterface_);
  initializeFootKinematics();
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void LeggedRobotPreComputation::request(RequestSet request, scalar_t t, const vector_t& x, const vector_t& u) {
  footKinematicsValid_ = false;
  footKinematicsDerivativesValid_ = false;
  if (!request.containsAny(Request::Cost + Request::Constraint + Request::SoftConstraint)) {
    return;
  }

  // lambda to set config for normal velocity constraints
  auto eeNormalVelConConfig = [&](size_t footIndex) {
    return makeSwingNormalVelocityConstraintConfig(swingTrajectoryPlannerPtr_->getZpositionConstraint(footIndex, t),
                                                   swingTrajectoryPlannerPtr_->getZvelocityConstraint(footIndex, t),
                                                   swingPositionErrorGain_);
  };

  if (request.contains(Request::Constraint)) {
    for (size_t i = 0; i < info_.numThreeDofContacts; i++) {
      eeNormalVelConConfigs_[i] = eeNormalVelConConfig(i);
    }
  }

  const auto& model = pinocchioInterface_.getModel();
  auto& data = pinocchioInterface_.getData();
  const vector_t q = mappingPtr_->getPinocchioJointPosition(x);
  if (useSharedFootKinematics_ && request.contains(Request::Constraint)) {
    const bool approximate = request.contains(Request::Approximation);
    updateCentroidalDynamics(pinocchioInterface_, info_, q);
    const vector_t v = mappingPtr_->getPinocchioJointVelocity(x, u);
    if (approximate) {
      updateCentroidalDynamicsDerivatives(pinocchioInterface_, info_, q, v);
      // The full centroidal pass also fills the world joint Jacobians and
      // velocities consumed by the frame velocity derivative algorithm.
      if (info_.centroidalModelType == CentroidalModelType::SingleRigidBodyDynamics) {
        const vector_t zeroAcceleration = vector_t::Zero(model.nv);
        pinocchio::computeForwardKinematicsDerivatives(model, data, q, v, zeroAcceleration);
      }
    } else {
      pinocchio::forwardKinematics(model, data, q, v);
      pinocchio::updateFramePlacements(model, data);
    }
    updateFootKinematics(x, q, v, approximate);
    return;
  }

  if (request.contains(Request::Approximation)) {
    pinocchio::forwardKinematics(model, data, q);
    pinocchio::updateFramePlacements(model, data);
    pinocchio::updateGlobalPlacements(model, data);
    pinocchio::computeJointJacobians(model, data);

    updateCentroidalDynamics(pinocchioInterface_, info_, q);
    vector_t v = mappingPtr_->getPinocchioJointVelocity(x, u);
    updateCentroidalDynamicsDerivatives(pinocchioInterface_, info_, q, v);
  } else {
    pinocchio::forwardKinematics(model, data, q);
    pinocchio::updateFramePlacements(model, data);
  }
}

void LeggedRobotPreComputation::requestPreJump(RequestSet, scalar_t, const vector_t&) {
  footKinematicsValid_ = false;
  footKinematicsDerivativesValid_ = false;
}

void LeggedRobotPreComputation::requestFinal(RequestSet, scalar_t, const vector_t&) {
  footKinematicsValid_ = false;
  footKinematicsDerivativesValid_ = false;
}

bool LeggedRobotPreComputation::hasFootKinematics(bool needDerivatives) const {
  return footKinematicsValid_ && (!needDerivatives || footKinematicsDerivativesValid_);
}

void LeggedRobotPreComputation::initializeFootKinematics() {
  if (!useSharedFootKinematics_) {
    return;
  }
  footKinematics_.resize(info_.numThreeDofContacts);
  for (auto& foot : footKinematics_) {
    foot.positionDfdx.setZero(3, info_.stateDim);
    foot.velocityDfdx.resize(3, info_.stateDim);
    foot.velocityDfdu.resize(3, info_.inputDim);
  }
  frameVelocityPartialQ_.resize(6, info_.generalizedCoordinatesNum);
  frameVelocityPartialV_.resize(6, info_.generalizedCoordinatesNum);
  footVelocityPartialQ_.resize(3 * info_.numThreeDofContacts, info_.generalizedCoordinatesNum);
  footVelocityPartialV_.resize(3 * info_.numThreeDofContacts, info_.generalizedCoordinatesNum);
}

void LeggedRobotPreComputation::updateFootKinematics(const vector_t& x, const vector_t& q, const vector_t& v, bool approximate) {
  constexpr auto referenceFrame = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;
  const auto& model = pinocchioInterface_.getModel();
  auto& data = pinocchioInterface_.getData();
  auto& partialQ = frameVelocityPartialQ_;
  auto& partialV = frameVelocityPartialV_;
  Eigen::Matrix3d eulerAxes;
  Eigen::Matrix3d angularVelocityPartialEuler;
  vector3_t baseAngularVelocity;
  if (approximate) {
    eulerAxes = getMappingFromEulerAnglesZyxDerivativeToGlobalAngularVelocity(vector3_t(q.segment<3>(3)));
    baseAngularVelocity.noalias() = eulerAxes * v.segment<3>(3);
    angularVelocityPartialEuler.col(0) = eulerAxes.col(0).cross(baseAngularVelocity);
    angularVelocityPartialEuler.col(1) = v(5) * eulerAxes.col(1).cross(eulerAxes.col(2));
    angularVelocityPartialEuler.col(2).setZero();
  }
  for (size_t i = 0; i < footKinematics_.size(); ++i) {
    const auto frameId = info_.endEffectorFrameIndices[i];
    const auto frameVelocity = pinocchio::getFrameVelocity(model, data, frameId, referenceFrame);
    auto& foot = footKinematics_[i];
    foot.position = data.oMf[frameId].translation();
    foot.velocity = frameVelocity.linear();
    if (approximate) {
      partialQ.setZero();
      partialV.setZero();
      pinocchio::getFrameVelocityDerivatives(model, data, frameId, referenceFrame, partialQ, partialV);
      // Apply the LOCAL_WORLD_ALIGNED derivative correction also used by
      // PinocchioEndEffectorKinematics.
      auto footPartialQ = footVelocityPartialQ_.middleRows<3>(3 * i);
      footPartialQ = partialQ.topRows<3>();
      footPartialQ.noalias() += skewSymmetricMatrix(vector3_t(frameVelocity.angular())) * partialV.topRows<3>();
      // Pinocchio's generic frame derivative omits the q-dependence of the
      // composite base's Euler rate axes. Differentiate the world velocity
      // v_base + omega x offset + R * v_leg at fixed generalized velocity.
      const vector3_t offset = foot.position - q.head<3>();
      const vector3_t legVelocity = foot.velocity - v.head<3>() - baseAngularVelocity.cross(offset);
      for (Eigen::Index axis = 0; axis < 3; ++axis) {
        footPartialQ.col(3 + axis) = angularVelocityPartialEuler.col(axis).cross(offset) +
                                    baseAngularVelocity.cross(eulerAxes.col(axis).cross(offset)) +
                                    eulerAxes.col(axis).cross(legVelocity);
      }
      footVelocityPartialV_.middleRows<3>(3 * i) = partialV.topRows<3>();
      // The translational velocity derivative with respect to v is the
      // position Jacobian. In the centroidal state q follows momentum.
      foot.positionDfdx.rightCols(model.nv) = partialV.topRows<3>();
    }
  }
  if (approximate) {
    const auto derivatives = mappingPtr_->getOcs2Jacobian(x, footVelocityPartialQ_, footVelocityPartialV_);
    for (size_t i = 0; i < footKinematics_.size(); ++i) {
      footKinematics_[i].velocityDfdx = derivatives.first.middleRows<3>(3 * i);
      footKinematics_[i].velocityDfdu = derivatives.second.middleRows<3>(3 * i);
    }
  }
  footKinematicsValid_ = true;
  footKinematicsDerivativesValid_ = approximate;
}

}  // namespace legged_robot
}  // namespace ocs2
