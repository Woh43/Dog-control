//
// Created by qiayuan on 2022/7/1.
//
#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include "legged_wbc/WbcBase.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <utility>

namespace legged {
WbcBase::WbcBase(const PinocchioInterface& pinocchioInterface, CentroidalModelInfo info, const PinocchioEndEffectorKinematics& eeKinematics)
    : pinocchioInterfaceMeasured_(pinocchioInterface),
      pinocchioInterfaceDesired_(pinocchioInterface),
      info_(std::move(info)),
      mapping_(info_),
      inputLast_(vector_t::Zero(info_.inputDim)),
      eeKinematics_(eeKinematics.clone()) {
  numPhysicalDecisionVars_ = info_.generalizedCoordinatesNum +
                             3 * info_.numThreeDofContacts +
                             info_.actuatedDofNum;
  numJointLimitSlacks_ = 2 * info_.actuatedDofNum;
  numDecisionVars_ = numPhysicalDecisionVars_ + numJointLimitSlacks_;
  qMeasured_ = vector_t(info_.generalizedCoordinatesNum);
  vMeasured_ = vector_t(info_.generalizedCoordinatesNum);
  contactNormalForceUpperBounds_ = vector_t::Constant(
      info_.numThreeDofContacts, std::numeric_limits<scalar_t>::infinity());
  jointTorqueUpperBounds_ = vector_t::Constant(
      info_.actuatedDofNum, std::numeric_limits<scalar_t>::infinity());
  motorPdNominal_ = motorPdLower_ = motorPdUpper_ = vector_t::Zero(info_.actuatedDofNum);
  lastBaseVerticalJointAccelerationCoupling_ = vector_t::Zero(info_.actuatedDofNum);
}

void WbcBase::setStanceForwardAcceleration(scalar_t acceleration) {
  if (!std::isfinite(acceleration) || std::abs(acceleration) > 0.301) {
    throw std::invalid_argument("invalid stance acceleration");
  }
  stanceForwardAcceleration_ = acceleration;
}

void WbcBase::setJointTorqueUpperBounds(const vector_t& bounds) {
  if (bounds.size() != static_cast<Eigen::Index>(info_.actuatedDofNum)) {
    throw std::invalid_argument("wrong number of joint torque bounds");
  }
  for (Eigen::Index i = 0; i < bounds.size(); ++i) {
    if (std::isnan(bounds(i)) || bounds(i) < 0.0) {
      throw std::invalid_argument("joint torque bounds must be nonnegative or +infinity");
    }
  }
  jointTorqueUpperBounds_ = bounds;
}

void WbcBase::setMotorPdTorqueModel(const vector_t& nominal, const vector_t& lower,
                                   const vector_t& upper) {
  const auto size = static_cast<Eigen::Index>(info_.actuatedDofNum);
  if (nominal.size() != size || lower.size() != size || upper.size() != size ||
      !nominal.allFinite() || !lower.allFinite() || !upper.allFinite() ||
      (lower.array() > nominal.array()).any() ||
      (nominal.array() > upper.array()).any()) {
    throw std::invalid_argument("invalid motor PD torque interval");
  }
  motorPdNominal_ = nominal;
  motorPdLower_ = lower;
  motorPdUpper_ = upper;
}

void WbcBase::setNominalHeightFeedback(scalar_t reference, scalar_t maxCorrection) {
  if (!std::isfinite(reference) || !std::isfinite(maxCorrection) || maxCorrection < 0.0) {
    throw std::invalid_argument("invalid nominal height feedback");
  }
  nominalHeightReference_ = reference;
  maxNominalHeightCorrection_ = maxCorrection;
}

void WbcBase::setStanceHeightReference(std::optional<std::pair<scalar_t, scalar_t>> reference,
                                       scalar_t extraMotionAcceleration, bool parkedTrial) {
  if ((reference && (!std::isfinite(reference->first) || !std::isfinite(reference->second))) ||
      !std::isfinite(extraMotionAcceleration) || extraMotionAcceleration < 0.0) {
    throw std::invalid_argument("invalid stance height reference");
  }
  parkedTrial_ = parkedTrial;
  stanceHeightReference_ = reference;
  extraMotionHeightAcceleration_ = reference ? extraMotionAcceleration : 0.0;
}

void WbcBase::setContactNormalForceUpperBounds(const vector_t& bounds) {
  if (bounds.size() != static_cast<Eigen::Index>(info_.numThreeDofContacts)) {
    throw std::invalid_argument("wrong number of contact-force bounds");
  }
  for (Eigen::Index i = 0; i < bounds.size(); ++i) {
    if (std::isnan(bounds(i)) || bounds(i) < 0.0) {
      throw std::invalid_argument("contact-force bounds must be nonnegative or +infinity");
    }
  }
  contactNormalForceUpperBounds_ = bounds;
}

void WbcBase::setContactMotionWeights(const std::array<scalar_t, 4>& weights) {
  for (const auto weight : weights) {
    if (!std::isfinite(weight) || weight < 0.0 || weight > 1.0) {
      throw std::invalid_argument("contact motion weights must be finite and in [0, 1]");
    }
  }
  contactMotionWeights_ = weights;
}

void WbcBase::setStopLandingReferences(const StopLandingReferences& references) {
  for (const auto& reference : references) {
    if (reference && (!reference->first.allFinite() || !reference->second.allFinite())) {
      throw std::invalid_argument("invalid stop landing reference");
    }
  }
  stopLandingReferences_ = references;
}

vector_t WbcBase::update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode,
                         scalar_t /*period*/) {
  lastBaseVerticalAccelerationTarget_ = std::numeric_limits<scalar_t>::quiet_NaN();
  lastBaseVerticalJointAccelerationCoupling_.setZero();
  lastNominalHeightCorrection_ = std::numeric_limits<scalar_t>::quiet_NaN();
  contactFlag_ = modeNumber2StanceLeg(mode);
  numContacts_ = 0;
  numStationaryContacts_ = 0;
  for (size_t i = 0; i < contactFlag_.size(); ++i) {
    if (!contactFlag_[i]) continue;
    ++numContacts_;
    numStationaryContacts_ += contactMotionWeights_[i] == 1.0;
  }

  updateMeasured(rbdStateMeasured);
  updateDesired(stateDesired, inputDesired);

  return {};
}

void WbcBase::updateMeasured(const vector_t& rbdStateMeasured) {
  qMeasured_.head<3>() = rbdStateMeasured.segment<3>(3);
  qMeasured_.segment<3>(3) = rbdStateMeasured.head<3>();
  qMeasured_.tail(info_.actuatedDofNum) = rbdStateMeasured.segment(6, info_.actuatedDofNum);
  vMeasured_.head<3>() = rbdStateMeasured.segment<3>(info_.generalizedCoordinatesNum + 3);
  vMeasured_.segment<3>(3) = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(
      qMeasured_.segment<3>(3), rbdStateMeasured.segment<3>(info_.generalizedCoordinatesNum));
  vMeasured_.tail(info_.actuatedDofNum) = rbdStateMeasured.segment(info_.generalizedCoordinatesNum + 6, info_.actuatedDofNum);

  const auto& model = pinocchioInterfaceMeasured_.getModel();
  auto& data = pinocchioInterfaceMeasured_.getData();

  // For floating base EoM task
  pinocchio::forwardKinematics(model, data, qMeasured_, vMeasured_);
  pinocchio::computeJointJacobians(model, data);
  pinocchio::updateFramePlacements(model, data);
  pinocchio::crba(model, data, qMeasured_);
  data.M.triangularView<Eigen::StrictlyLower>() = data.M.transpose().triangularView<Eigen::StrictlyLower>();
  pinocchio::nonLinearEffects(model, data, qMeasured_, vMeasured_);
  j_ = matrix_t(3 * info_.numThreeDofContacts, info_.generalizedCoordinatesNum);
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
    Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jac;
    jac.setZero(6, info_.generalizedCoordinatesNum);
    pinocchio::getFrameJacobian(model, data, info_.endEffectorFrameIndices[i], pinocchio::LOCAL_WORLD_ALIGNED, jac);
    j_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) = jac.template topRows<3>();
  }

  // For not contact motion task
  pinocchio::computeJointJacobiansTimeVariation(model, data, qMeasured_, vMeasured_);
  dj_ = matrix_t(3 * info_.numThreeDofContacts, info_.generalizedCoordinatesNum);
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
    Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jac;
    jac.setZero(6, info_.generalizedCoordinatesNum);
    pinocchio::getFrameJacobianTimeVariation(model, data, info_.endEffectorFrameIndices[i], pinocchio::LOCAL_WORLD_ALIGNED, jac);
    dj_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) = jac.template topRows<3>();
  }
}

void WbcBase::updateDesired(const vector_t& stateDesired, const vector_t& inputDesired) {
  const auto& model = pinocchioInterfaceDesired_.getModel();
  auto& data = pinocchioInterfaceDesired_.getData();

  mapping_.setPinocchioInterface(pinocchioInterfaceDesired_);
  const auto qDesired = mapping_.getPinocchioJointPosition(stateDesired);
  pinocchio::forwardKinematics(model, data, qDesired);
  pinocchio::computeJointJacobians(model, data, qDesired);
  pinocchio::updateFramePlacements(model, data);
  updateCentroidalDynamics(pinocchioInterfaceDesired_, info_, qDesired);
  const vector_t vDesired = mapping_.getPinocchioJointVelocity(stateDesired, inputDesired);
  pinocchio::forwardKinematics(model, data, qDesired, vDesired);
}

Task WbcBase::formulateFloatingBaseEomTask() {
  auto& data = pinocchioInterfaceMeasured_.getData();

  matrix_t s(info_.actuatedDofNum, info_.generalizedCoordinatesNum);
  s.block(0, 0, info_.actuatedDofNum, 6).setZero();
  s.block(0, 6, info_.actuatedDofNum, info_.actuatedDofNum).setIdentity();

  matrix_t a(info_.generalizedCoordinatesNum, numDecisionVars_);
  a.setZero();
  a.block(0, 0, info_.generalizedCoordinatesNum,
          info_.generalizedCoordinatesNum) = data.M;
  a.block(0, info_.generalizedCoordinatesNum,
          info_.generalizedCoordinatesNum,
          3 * info_.numThreeDofContacts) = -j_.transpose();
  a.block(0,
          info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts,
          info_.generalizedCoordinatesNum, info_.actuatedDofNum) =
      -s.transpose();
  vector_t b = -data.nle;
  b.tail(info_.actuatedDofNum) += motorPdNominal_;

  return {a, b, matrix_t(), vector_t()};
}

Task WbcBase::formulateTorqueLimitsTask() {
  matrix_t d(2 * info_.actuatedDofNum, numDecisionVars_);
  d.setZero();
  matrix_t i = matrix_t::Identity(info_.actuatedDofNum, info_.actuatedDofNum);
  d.block(0, info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts, info_.actuatedDofNum, info_.actuatedDofNum) = i;
  d.block(info_.actuatedDofNum, info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts, info_.actuatedDofNum,
          info_.actuatedDofNum) = -i;
  vector_t f(2 * info_.actuatedDofNum);
  for (size_t j = 0; j < info_.actuatedDofNum; ++j) {
    const scalar_t limit = std::min(torqueLimits_(j % 3), jointTorqueUpperBounds_(j));
    // Retain the independent FF field cap and additionally bound the total
    // requested actuator torque for every PD value in the declared window.
    f(j) = std::min(limit, torqueLimits_(j % 3) - motorPdUpper_(j));
    f(info_.actuatedDofNum + j) =
        std::min(limit, torqueLimits_(j % 3) + motorPdLower_(j));
  }

  return {matrix_t(), vector_t(), d, f};
}

Task WbcBase::formulateJointLimitsTask() {
  const size_t jointCount = info_.actuatedDofNum;
  matrix_t d(4 * jointCount, numDecisionVars_);
  d.setZero();
  vector_t f(4 * jointCount);
  f.setZero();
  const auto& model = pinocchioInterfaceMeasured_.getModel();
  const scalar_t horizon = std::max<scalar_t>(jointLimitHorizon_, 1e-3);
  const scalar_t accelerationScale = 2.0 / (horizon * horizon);

  for (size_t i = 0; i < jointCount; ++i) {
    const Eigen::Index qIndex = static_cast<Eigen::Index>(6 + i);
    const scalar_t lower = model.lowerPositionLimit(qIndex) + jointPositionMargin_;
    const scalar_t upper = model.upperPositionLimit(qIndex) - jointPositionMargin_;
    const scalar_t predictedWithoutAccel =
        qMeasured_(qIndex) + horizon * vMeasured_(qIndex);

    // q(T) = q + qdot*T + 0.5*qdd*T^2 must remain inside the
    // position limits. The QP is resolved every WBC cycle, so this acts as a
    // velocity-aware braking constraint before the hard URDF boundary.
    const Eigen::Index upperSlack = static_cast<Eigen::Index>(
        numPhysicalDecisionVars_ + 2 * i);
    const Eigen::Index lowerSlack = upperSlack + 1;
    d(4 * i, qIndex) = 1.0;
    d(4 * i, upperSlack) = -1.0;
    f(4 * i) = accelerationScale * (upper - predictedWithoutAccel);
    d(4 * i + 1, qIndex) = -1.0;
    d(4 * i + 1, lowerSlack) = -1.0;
    f(4 * i + 1) = accelerationScale * (predictedWithoutAccel - lower);
    d(4 * i + 2, upperSlack) = -1.0;
    d(4 * i + 3, lowerSlack) = -1.0;
  }
  return {matrix_t(), vector_t(), d, f};
}

Task WbcBase::formulateJointLimitSlackTask() {
  matrix_t a(numJointLimitSlacks_, numDecisionVars_);
  a.setZero();
  a.rightCols(numJointLimitSlacks_).setIdentity();
  return {a, vector_t::Zero(numJointLimitSlacks_), matrix_t(), vector_t()};
}

Task WbcBase::formulateNoContactMotionTask() {
  matrix_t a(3 * numStationaryContacts_, numDecisionVars_);
  vector_t b(a.rows());
  a.setZero();
  b.setZero();
  size_t j = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; i++) {
    if (contactFlag_[i] && contactMotionWeights_[i] == 1.0) {
      a.block(3 * j, 0, 3, info_.generalizedCoordinatesNum) = j_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum);
      b.segment(3 * j, 3) = -dj_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) * vMeasured_;
      j++;
    }
  }

  return {a, b, matrix_t(), vector_t()};
}

Task WbcBase::formulateFrictionConeTask() {
  matrix_t a(3 * (info_.numThreeDofContacts - numContacts_), numDecisionVars_);
  a.setZero();
  size_t j = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
    if (!contactFlag_[i]) {
      a.block(3 * j++, info_.generalizedCoordinatesNum + 3 * i, 3, 3) = matrix_t::Identity(3, 3);
    }
  }
  vector_t b(a.rows());
  b.setZero();

  matrix_t frictionPyramic(5, 3);  // clang-format off
  frictionPyramic << 0, 0, -1,
                     1, 0, -frictionCoeff_,
                    -1, 0, -frictionCoeff_,
                     0, 1, -frictionCoeff_,
                     0,-1, -frictionCoeff_;  // clang-format on

  size_t boundedContacts = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
    boundedContacts += contactFlag_[i] && std::isfinite(contactNormalForceUpperBounds_(i));
  }
  const size_t coneRows = 5 * numContacts_ + 3 * (info_.numThreeDofContacts - numContacts_);
  matrix_t d(coneRows + boundedContacts, numDecisionVars_);
  d.setZero();
  j = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
    if (contactFlag_[i]) {
      d.block(5 * j++, info_.generalizedCoordinatesNum + 3 * i, 5, 3) = frictionPyramic;
    }
  }
  vector_t f = Eigen::VectorXd::Zero(d.rows());
  size_t boundRow = coneRows;
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
    if (contactFlag_[i] && std::isfinite(contactNormalForceUpperBounds_(i))) {
      d(boundRow, info_.generalizedCoordinatesNum + 3 * i + 2) = 1.0;
      f(boundRow++) = contactNormalForceUpperBounds_(i);
    }
  }

  return {a, b, d, f};
}

Task WbcBase::formulateBaseAccelTask(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period) {
  matrix_t a(6, numDecisionVars_);
  a.setZero();
  a.block(0, 0, 6, 6) = matrix_t::Identity(6, 6);

  // An observation epoch restart must not turn the first velocity target into
  // a fictitious acceleration over one controller step.
  vector_t jointAccel = vector_t::Zero(info_.actuatedDofNum);
  if (inputHistoryInitialized_) {
    jointAccel = centroidal_model::getJointVelocities(inputDesired - inputLast_, info_) / period;
  }
  inputLast_ = inputDesired;
  inputHistoryInitialized_ = true;
  mapping_.setPinocchioInterface(pinocchioInterfaceDesired_);

  const auto& model = pinocchioInterfaceDesired_.getModel();
  auto& data = pinocchioInterfaceDesired_.getData();
  const auto qDesired = mapping_.getPinocchioJointPosition(stateDesired);
  const vector_t vDesired = mapping_.getPinocchioJointVelocity(stateDesired, inputDesired);

  const auto& A = getCentroidalMomentumMatrix(pinocchioInterfaceDesired_);
  const Matrix6 Ab = A.template leftCols<6>();
  const auto AbInv = computeFloatingBaseCentroidalMomentumMatrixInverse(Ab);
  const auto Aj = A.rightCols(info_.actuatedDofNum);
  const auto ADot = pinocchio::dccrba(model, data, qDesired, vDesired);
  Vector6 centroidalMomentumRate = info_.robotMass * getNormalizedCentroidalMomentumRate(pinocchioInterfaceDesired_, info_, inputDesired);
  centroidalMomentumRate.noalias() -= ADot * vDesired;
  if (useJointAccelerationDecision_) {
    // Ab*qdd_base + Aj*qdd_joint + Adot*v = hdot. Keeping qdd_joint
    // as a decision variable removes contact-boundary input derivatives.
    // This is a centroidal-momentum-rate objective, not the legacy base-only
    // acceleration objective; the switch permits a controlled comparison.
    const matrix_t coupling = AbInv * Aj;
    a.block(0, 6, 6, info_.actuatedDofNum) = coupling;
    lastBaseVerticalJointAccelerationCoupling_ = coupling.row(2).transpose();
  } else {
    centroidalMomentumRate.noalias() -= Aj * jointAccel;
  }

  Vector6 b = AbInv * centroidalMomentumRate;

  vector3_t positionError = qDesired.head<3>() - qMeasured_.head<3>();
  vector3_t velocityError = vDesired.head<3>() - vMeasured_.head<3>();
  const bool replaceStanceHeight = stanceHeightReference_ && extraMotionHeightAcceleration_ == 0.0;
  if (replaceStanceHeight) {
    positionError.z() = stanceHeightReference_->first - qMeasured_(2);
    velocityError.z() = stanceHeightReference_->second - vMeasured_(2);
  }
  vector3_t orientationError =
      qDesired.segment<3>(3) - qMeasured_.segment<3>(3);
  orientationError(0) = std::remainder(
      orientationError(0), 2.0 * std::acos(-1.0));
  b.head<3>() +=
      basePositionKp_.cwiseProduct(positionError) +
      basePositionKd_.cwiseProduct(velocityError);
  b.tail<3>() +=
      baseOrientationKp_.cwiseProduct(orientationError) +
      baseOrientationKd_.cwiseProduct(
          vDesired.segment<3>(3) - vMeasured_.segment<3>(3));

  // Simulation comparison only, with a quiet planted reference. Bound the
  // added z and pitch accelerations independently of the ordinary tasks.
  if (parkedTrial_ && replaceStanceHeight && numStationaryContacts_ == info_.numThreeDofContacts) {
    b(2) += std::clamp(20. * positionError.z(), -.6, .6);
    b(4) += std::clamp(30. * orientationError.y(), -1.2, 1.2);
  }

  // Correct the base-height objective only. Changing stateDesired(8) itself
  // would also move the desired feet in world coordinates.
  lastNominalHeightCorrection_ = replaceStanceHeight ? 0.0 : std::clamp(
      basePositionKp_(2) * (nominalHeightReference_ - qDesired(2)),
      -maxNominalHeightCorrection_, maxNominalHeightCorrection_);
  if (stanceHeightReference_ && extraMotionHeightAcceleration_ > 0.0) {
    const scalar_t recoveryCorrection =
        basePositionKp_(2) * (stanceHeightReference_->first - qDesired(2)) +
        basePositionKd_(2) * (stanceHeightReference_->second - vDesired(2));
    lastNominalHeightCorrection_ += std::clamp(
        recoveryCorrection - lastNominalHeightCorrection_, 0.0, extraMotionHeightAcceleration_);
  }
  b(2) += lastNominalHeightCorrection_;
  // Horizontal acceleration only. Keep the feet and the NMPC pose unchanged.
  if (numStationaryContacts_ == info_.numThreeDofContacts && stanceForwardAcceleration_ != 0.) {
    b(0) += std::cos(qMeasured_(3)) * stanceForwardAcceleration_;
    b(1) += std::sin(qMeasured_(3)) * stanceForwardAcceleration_;
  }

  // Observe the existing target without recomputing the stateful task.
  lastBaseVerticalAccelerationTarget_ = b(2);
  return {a, b, matrix_t(), vector_t()};
}

Task WbcBase::formulateSwingLegTask() {
  eeKinematics_->setPinocchioInterface(pinocchioInterfaceMeasured_);
  std::vector<vector3_t> posMeasured = eeKinematics_->getPosition(vector_t());
  std::vector<vector3_t> velMeasured = eeKinematics_->getVelocity(vector_t(), vector_t());
  eeKinematics_->setPinocchioInterface(pinocchioInterfaceDesired_);
  std::vector<vector3_t> posDesired = eeKinematics_->getPosition(vector_t());
  std::vector<vector3_t> velDesired = eeKinematics_->getVelocity(vector_t(), vector_t());

  matrix_t a(3 * (info_.numThreeDofContacts - numStationaryContacts_), numDecisionVars_);
  vector_t b(a.rows());
  a.setZero();
  b.setZero();
  size_t j = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
    const scalar_t motionWeight = contactFlag_[i] ? 1.0 - contactMotionWeights_[i] : 1.0;
    if (motionWeight > 0.0) {
      const auto& landing = stopLandingReferences_[i];
      if (landing) {
        posDesired[i] = landing->first;
        velDesired[i] = landing->second;
      }
      vector3_t accel = swingKp_ * (posDesired[i] - posMeasured[i]) + swingKd_ * (velDesired[i] - velMeasured[i]);
      constexpr scalar_t maxLandingAcceleration = 4.0;
      if (landing) accel.z() = std::clamp(accel.z(), -maxLandingAcceleration, maxLandingAcceleration);
      a.block(3 * j, 0, 3, info_.generalizedCoordinatesNum) =
          motionWeight * j_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum);
      b.segment(3 * j, 3) =
          motionWeight * (accel - dj_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) * vMeasured_);
      j++;
    }
  }

  return {a, b, matrix_t(), vector_t()};
}

Task WbcBase::formulateContactForceTask(const vector_t& inputDesired) const {
  matrix_t a(3 * info_.numThreeDofContacts, numDecisionVars_);
  vector_t b(a.rows());
  a.setZero();

  for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
    a.block(3 * i, info_.generalizedCoordinatesNum + 3 * i, 3, 3) = matrix_t::Identity(3, 3);
  }
  b = inputDesired.head(a.rows());

  return {a, b, matrix_t(), vector_t()};
}

void WbcBase::loadTasksSetting(const std::string& taskFile, bool verbose) {
  // Load task file
  torqueLimits_ = vector_t(info_.actuatedDofNum / 4);
  loadData::loadEigenMatrix(taskFile, "torqueLimitsTask", torqueLimits_);
  if (verbose) {
    std::cerr << "\n #### Torque Limits Task:";
    std::cerr << "\n #### =============================================================================\n";
    std::cerr << "\n #### HAA HFE KFE: " << torqueLimits_.transpose() << "\n";
    std::cerr << " #### =============================================================================\n";
  }
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  std::string prefix = "frictionConeTask.";
  if (verbose) {
    std::cerr << "\n #### Friction Cone Task:";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, frictionCoeff_, prefix + "frictionCoefficient", verbose);
  if (verbose) {
    std::cerr << " #### =============================================================================\n";
  }
  prefix = "swingLegTask.";
  if (verbose) {
    std::cerr << "\n #### Swing Leg Task:";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, swingKp_, prefix + "kp", verbose);
  loadData::loadPtreeValue(pt, swingKd_, prefix + "kd", verbose);
  loadData::loadEigenMatrix(
      taskFile, "baseAccelTask.positionKp", basePositionKp_);
  loadData::loadEigenMatrix(
      taskFile, "baseAccelTask.positionKd", basePositionKd_);
  loadData::loadEigenMatrix(
      taskFile, "baseAccelTask.orientationKp", baseOrientationKp_);
  loadData::loadEigenMatrix(
      taskFile, "baseAccelTask.orientationKd", baseOrientationKd_);
  prefix = "jointLimitsTask.";
  loadData::loadPtreeValue(
      pt, jointPositionMargin_, prefix + "positionMargin", verbose);
  loadData::loadPtreeValue(
      pt, jointLimitHorizon_, prefix + "predictionHorizon", verbose);
}

}  // namespace legged
