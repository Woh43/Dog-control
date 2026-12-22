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

#pragma once

#include <memory>
#include <string>

#include <ocs2_core/PreComputation.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>

#include "legged_interface/constraint/EndEffectorLinearConstraint.h"
#include "legged_interface/constraint/SwingTrajectoryPlanner.h"

namespace ocs2 {
namespace legged_robot {

/** Callback for caching and reference update */
class LeggedRobotPreComputation : public PreComputation {
 public:
  struct FootKinematics {
    vector3_t position;
    vector3_t velocity;
    matrix_t positionDfdx;
    matrix_t velocityDfdx;
    matrix_t velocityDfdu;
  };

  LeggedRobotPreComputation(PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                            const SwingTrajectoryPlanner& swingTrajectoryPlanner, scalar_t swingPositionErrorGain = 0.0,
                            bool useSharedFootKinematics = false);
  ~LeggedRobotPreComputation() override = default;

  LeggedRobotPreComputation* clone() const override { return new LeggedRobotPreComputation(*this); }

  void request(RequestSet request, scalar_t t, const vector_t& x, const vector_t& u) override;
  void requestPreJump(RequestSet request, scalar_t t, const vector_t& x) override;
  void requestFinal(RequestSet request, scalar_t t, const vector_t& x) override;

  const std::vector<EndEffectorLinearConstraint::Config>& getEeNormalVelocityConstraintConfigs() const { return eeNormalVelConConfigs_; }

  // The results are scoped to the last request of this worker's OCP clone.
  bool hasFootKinematics(bool needDerivatives) const;
  const FootKinematics& getFootKinematics(size_t index) const { return footKinematics_.at(index); }

  PinocchioInterface& getPinocchioInterface() { return pinocchioInterface_; }
  const PinocchioInterface& getPinocchioInterface() const { return pinocchioInterface_; }

 protected:
  LeggedRobotPreComputation(const LeggedRobotPreComputation& other);

 private:
  void initializeFootKinematics();
  void updateFootKinematics(const vector_t& x, const vector_t& q, const vector_t& v, bool approximate);

  PinocchioInterface pinocchioInterface_;
  CentroidalModelInfo info_;
  const SwingTrajectoryPlanner* swingTrajectoryPlannerPtr_;
  std::unique_ptr<CentroidalModelPinocchioMapping> mappingPtr_;
  const scalar_t swingPositionErrorGain_;
  const bool useSharedFootKinematics_;

  std::vector<EndEffectorLinearConstraint::Config> eeNormalVelConConfigs_;
  std::vector<FootKinematics> footKinematics_;
  Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> frameVelocityPartialQ_;
  Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> frameVelocityPartialV_;
  matrix_t footVelocityPartialQ_;
  matrix_t footVelocityPartialV_;
  bool footKinematicsValid_ = false;
  bool footKinematicsDerivativesValid_ = false;
};

}  // namespace legged_robot
}  // namespace ocs2
