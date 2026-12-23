//
// Created by qiayuan on 2022/7/1.
//

#pragma once

#include <array>
#include <limits>
#include <optional>
#include <utility>

#include "legged_wbc/Task.h"

#include <ocs2_centroidal_model/PinocchioCentroidalDynamics.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>

namespace legged {
using namespace ocs2;
using namespace legged_robot;

// Decision Variables: x = [\dot u^T, F^T, \tau^T]^T
class WbcBase {
  using Vector6 = Eigen::Matrix<scalar_t, 6, 1>;
  using Matrix6 = Eigen::Matrix<scalar_t, 6, 6>;

 public:
  WbcBase(const PinocchioInterface& pinocchioInterface, CentroidalModelInfo info, const PinocchioEndEffectorKinematics& eeKinematics);

  virtual void loadTasksSetting(const std::string& taskFile, bool verbose);

  virtual vector_t update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode,
                          scalar_t period);

  bool lastSolverSucceeded() const { return lastSolverSucceeded_; }
  scalar_t lastEqualityResidual() const { return lastEqualityResidual_; }
  scalar_t lastInequalityViolation() const { return lastInequalityViolation_; }
  // Local read-only telemetry: unweighted world base-z acceleration target
  // formed by the current task (dynamics feedforward + base feedback).
  // Not a measured acceleration; NaN until this update forms the task.
  scalar_t lastBaseVerticalAccelerationTarget() const { return lastBaseVerticalAccelerationTarget_; }
  const vector_t& lastBaseVerticalJointAccelerationCoupling() const { return lastBaseVerticalJointAccelerationCoupling_; }
  scalar_t lastNominalHeightCorrection() const { return lastNominalHeightCorrection_; }
  // Local optional experiment: include the QP joint acceleration in the
  // centroidal task instead of differentiating a potentially discontinuous MPC
  // velocity input. This changes the task objective and is disabled by default.
  void setUseJointAccelerationDecision(bool enabled) { useJointAccelerationDecision_ = enabled; }
  void resetInputHistory() { inputHistoryInitialized_ = false; }
  void setJointTorqueUpperBounds(const vector_t& bounds);
  // The QP torque variables remain the protocol FF fields. Include the known
  // motor PD in rigid-body dynamics and constrain FF + the entire PD interval.
  // Zero vectors preserve the upstream FF-only formulation.
  void setMotorPdTorqueModel(const vector_t& nominal, const vector_t& lower,
                            const vector_t& upper);
  void setNominalHeightFeedback(scalar_t reference, scalar_t maxCorrection);
  void setStanceForwardAcceleration(scalar_t acceleration);
  // Apply a separate z/vz target to vertical feedback. A positive motion
  // limit bounds its extra upward acceleration on top of nominal feedback.
  void setStanceHeightReference(std::optional<std::pair<scalar_t, scalar_t>> reference,
                                scalar_t extraMotionAcceleration = 0., bool parkedTrial = false);
  // Local adapter: optional QP bounds for planned touchdown load transfer.
  void setContactNormalForceUpperBounds(const vector_t& bounds);
  // For a planned support foot, 1 enforces stationary contact and lower
  // values retain the soft landing task without altering the force constraints.
  void setContactMotionWeights(const std::array<scalar_t, 4>& weights);
  // World foot position and velocity from the bounded motor q/dq reference.
  using StopLandingReferences = std::array<std::optional<std::pair<vector3_t, vector3_t>>, 4>;
  void setStopLandingReferences(const StopLandingReferences& references);
  scalar_t frictionCoefficient() const { return frictionCoeff_; }
  scalar_t jointPositionMargin() const { return jointPositionMargin_; }

 protected:
  void updateMeasured(const vector_t& rbdStateMeasured);
  void updateDesired(const vector_t& stateDesired, const vector_t& inputDesired);

  size_t getNumDecisionVars() const { return numDecisionVars_; }
  size_t getNumPhysicalDecisionVars() const { return numPhysicalDecisionVars_; }

  Task formulateFloatingBaseEomTask();
  Task formulateTorqueLimitsTask();
  Task formulateJointLimitsTask();
  Task formulateJointLimitSlackTask();
  Task formulateNoContactMotionTask();
  Task formulateFrictionConeTask();
  Task formulateBaseAccelTask(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period);
  Task formulateSwingLegTask();
  Task formulateContactForceTask(const vector_t& inputDesired) const;

  size_t numDecisionVars_;
  size_t numPhysicalDecisionVars_;
  size_t numJointLimitSlacks_;
  PinocchioInterface pinocchioInterfaceMeasured_, pinocchioInterfaceDesired_;
  CentroidalModelInfo info_;

  std::unique_ptr<PinocchioEndEffectorKinematics> eeKinematics_;
  CentroidalModelPinocchioMapping mapping_;

  vector_t qMeasured_, vMeasured_, inputLast_;
  matrix_t j_, dj_;
  contact_flag_t contactFlag_{};
  size_t numContacts_{};
  size_t numStationaryContacts_{};

  // Task Parameters:
  vector_t torqueLimits_;
  vector_t contactNormalForceUpperBounds_;
  vector_t jointTorqueUpperBounds_;
  vector_t motorPdNominal_, motorPdLower_, motorPdUpper_;
  std::array<scalar_t, 4> contactMotionWeights_{{1.0, 1.0, 1.0, 1.0}};
  scalar_t frictionCoeff_{}, swingKp_{}, swingKd_{};
  vector3_t basePositionKp_ = vector3_t::Zero();
  vector3_t basePositionKd_ = vector3_t::Zero();
  vector3_t baseOrientationKp_ = vector3_t::Zero();
  vector3_t baseOrientationKd_ = vector3_t::Zero();
  scalar_t jointPositionMargin_{0.10}, jointLimitHorizon_{0.05};
  bool lastSolverSucceeded_ = false;
  scalar_t lastEqualityResidual_ = 0.0;
  scalar_t lastInequalityViolation_ = 0.0;
  scalar_t lastBaseVerticalAccelerationTarget_ = std::numeric_limits<scalar_t>::quiet_NaN();
  vector_t lastBaseVerticalJointAccelerationCoupling_;
  scalar_t lastNominalHeightCorrection_ = std::numeric_limits<scalar_t>::quiet_NaN();
  bool inputHistoryInitialized_ = false;
  bool useJointAccelerationDecision_ = false;
  scalar_t nominalHeightReference_ = 0.0;
  scalar_t maxNominalHeightCorrection_ = 0.0;
  scalar_t extraMotionHeightAcceleration_ = 0.0;
  bool parkedTrial_ = false;
  scalar_t stanceForwardAcceleration_ = 0.0;
  std::optional<std::pair<scalar_t, scalar_t>> stanceHeightReference_;
  StopLandingReferences stopLandingReferences_{};
};

}  // namespace legged
