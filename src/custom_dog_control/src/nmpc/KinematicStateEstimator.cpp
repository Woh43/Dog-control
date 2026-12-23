#include "custom_dog_control/nmpc/KinematicStateEstimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

namespace custom_dog_control {
namespace {

Eigen::Quaterniond QuaternionFrom(const ImuSample& imu) {
  Eigen::Quaterniond quaternion(
      imu.orientation_wxyz[0], imu.orientation_wxyz[1],
      imu.orientation_wxyz[2], imu.orientation_wxyz[3]);
  if (!std::isfinite(quaternion.norm()) || quaternion.norm() < 1e-6) {
    // 退回单位姿态以保持运算可定义；此处不会单独将本次输出标为无效。
    return Eigen::Quaterniond::Identity();
  }
  return quaternion.normalized();
}

}  // namespace

Eigen::Vector3d EulerZyxFromRotation(const Eigen::Matrix3d& rotation) {
  const double pitch = std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0));
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  const double roll = std::atan2(rotation(2, 1), rotation(2, 2));
  return {yaw, pitch, roll};
}

KinematicStateEstimator::KinematicStateEstimator(
    const ocs2::PinocchioInterface& interface,
    ocs2::CentroidalModelInfo info,
    EstimatorNoise noise,
    double flat_ground_foot_center_height_m)
    : pinocchio_interface_(interface), info_(std::move(info)), noise_(noise),
      flat_ground_foot_center_height_m_(flat_ground_foot_center_height_m) {
  if (!std::isfinite(flat_ground_foot_center_height_m_) ||
      flat_ground_foot_center_height_m_ < 0.0) {
    throw std::invalid_argument(
        "flat-ground foot-center height must be finite and non-negative");
  }
  if (!std::isfinite(noise_.planned_contact_delay_s) ||
      noise_.planned_contact_delay_s < 0.0 ||
      !std::isfinite(noise_.planned_contact_ramp_s) ||
      noise_.planned_contact_ramp_s < 0.0 ||
      !std::isfinite(noise_.planned_contact_delay_s + noise_.planned_contact_ramp_s)) {
    throw std::invalid_argument(
        "planned contact delay/ramp must be finite and non-negative");
  }
  if (!std::isfinite(noise_.rolling_foot_radius_m) ||
      noise_.rolling_foot_radius_m < 0.0 || noise_.rolling_foot_radius_m > 0.05) {
    throw std::invalid_argument("rolling_foot_radius_m must be finite and in [0, 0.05] m");
  }
  const auto& model = pinocchio_interface_.getModel();
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const auto joint_id = model.getJointId(std::string(kJointNames[i]));
    if (i % kJointsPerLeg == 2) knee_ids_[i / kJointsPerLeg] = joint_id;
    model_joint_slots_[i] = model.joints[joint_id].idx_q() - 6;
  }
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    observation_model_.block<3, 3>(3 * leg, 0) = Eigen::Matrix3d::Identity();
    observation_model_.block<3, 3>(3 * leg, 6 + 3 * leg) = -Eigen::Matrix3d::Identity();
    observation_model_.block<3, 3>(12 + 3 * leg, 3) = Eigen::Matrix3d::Identity();
    observation_model_(24 + leg, 6 + 3 * leg + 2) = 1.0;
  }
}

double KinematicStateEstimator::NominalSupportOffset(
    const std::array<double, kJointCount>& joints) const {
  const auto& model = pinocchio_interface_.getModel();
  pinocchio::Data data(model);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(model.nq);
  for (std::size_t i = 0; i < kJointCount; ++i) q(6 + model_joint_slots_[i]) = joints[i];
  pinocchio::framesForwardKinematics(model, data, q);
  double feet_x = 0., moment = 0.;
  for (const auto& name : kFootFrameNames) {
    const auto frame = model.getFrameId(std::string(name));
    feet_x += data.oMf.at(frame).translation().x() / kLegCount;
  }
  for (std::size_t i = 1; i < model.inertias.size(); ++i) {
    const auto& inertia = model.inertias[i];
    moment += inertia.mass() * data.oMi[i].act(inertia.lever()).x();
  }
  const double offset = feet_x - moment / info_.robotMass;
  if (!std::isfinite(offset)) throw std::invalid_argument("invalid nominal support geometry");
  return offset;
}

void KinematicStateEstimator::PopulateSupportGeometry(FootVerticalKinematics& feet) const {
  if (!feet.valid || !feet.horizontal_valid) return;
  const auto& model = pinocchio_interface_.getModel();
  const auto& data = pinocchio_interface_.getData();
  Eigen::Vector3d weighted = Eigen::Vector3d::Zero();
  for (std::size_t i = 1; i < model.inertias.size(); ++i) {
    const auto& inertia = model.inertias[i];
    weighted += inertia.mass() * data.oMi[i].act(inertia.lever());
  }
  feet.com_xy = GroundSlope{weighted.x() / info_.robotMass, weighted.y() / info_.robotMass};
  // Approximate the lower knee housing from the calf axis. The lowest
  // spherical sole defines a local flat floor, not an observed collision.
  const double floor = *std::min_element(feet.height_m.begin(), feet.height_m.end()) -
      flat_ground_foot_center_height_m_;
  feet.rear_knee_clearance_m = std::min(data.oMi[knee_ids_[2]].translation().z(),
      data.oMi[knee_ids_[3]].translation().z()) - .022 - floor;
}

void KinematicStateEstimator::Reset(double nominal_height_m) {
  state_.setZero();
  state_(2) = nominal_height_m;
  covariance_.setIdentity();
  covariance_ *= 100.0;
  initialized_ = false;
  planned_contact_history_initialized_ = false;
  previous_planned_contacts_.fill(false);
  planned_contact_age_s_.fill(0.0);
  planned_contact_trust_.fill(0.0);
  contact_observer_.Reset();
}

void KinematicStateEstimator::AdvancePlannedContactTrust(
    const std::array<bool, kLegCount>& planned_contacts, double dt) {
  const double full_trust_age =
      noise_.planned_contact_delay_s + noise_.planned_contact_ramp_s;
  if (!planned_contact_history_initialized_) {
    // Reset commonly occurs while already standing. Do not discard those
    // existing support constraints as though a new touchdown had occurred.
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      planned_contact_age_s_[leg] = planned_contacts[leg] ? full_trust_age : 0.0;
      planned_contact_trust_[leg] = planned_contacts[leg] ? 1.0 : 0.0;
    }
    previous_planned_contacts_ = planned_contacts;
    planned_contact_history_initialized_ = true;
    return;
  }
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    if (!planned_contacts[leg]) {
      planned_contact_age_s_[leg] = 0.0;
      planned_contact_trust_[leg] = 0.0;
    } else {
      const double retained_trust =
          previous_planned_contacts_[leg] ? planned_contact_trust_[leg] : 0.0;
      // The transition sample starts at age zero; its dt belongs to the
      // preceding interval, which was still planned swing.
      planned_contact_age_s_[leg] = previous_planned_contacts_[leg]
          ? std::min(full_trust_age, planned_contact_age_s_[leg] + dt) : 0.0;
      if (planned_contact_age_s_[leg] < noise_.planned_contact_delay_s) {
        planned_contact_trust_[leg] = 0.0;
      } else if (noise_.planned_contact_ramp_s == 0.0) {
        planned_contact_trust_[leg] = 1.0;
      } else {
        const double alpha = std::clamp(
            (planned_contact_age_s_[leg] - noise_.planned_contact_delay_s) /
                noise_.planned_contact_ramp_s, 0.0, 1.0);
        planned_contact_trust_[leg] = alpha * alpha * (3.0 - 2.0 * alpha);
      }
      // A stop transfer may have already admitted the same planned contact.
      planned_contact_trust_[leg] = std::max(retained_trust, planned_contact_trust_[leg]);
    }
  }
  previous_planned_contacts_ = planned_contacts;
}

EstimatedState KinematicStateEstimator::Update(
    const JointSample& joints,
    const ImuSample& imu,
    const std::array<bool, kLegCount>& planned_contacts,
    double dt,
    double prediction_seconds,
    const std::array<double, kLegCount>* transfer_trust) {
  // Compatibility path: the legacy velocity controller explicitly assumes flat ground.
  ContactSupport support;
  support.contact = planned_contacts;
  support.height_valid = planned_contacts;
  support.foot_center_height.fill(flat_ground_foot_center_height_m_);
  return UpdateImpl(joints, imu, support, dt, prediction_seconds, true, transfer_trust);
}

EstimatedState KinematicStateEstimator::Update(
    const JointSample& joints, const ImuSample& imu,
    const ContactSupport& support, double dt, double prediction_seconds) {
  return UpdateImpl(joints, imu, support, dt, prediction_seconds, false);
}

EstimatedState KinematicStateEstimator::UpdateImpl(
    const JointSample& joints, const ImuSample& imu,
    const ContactSupport& support, double dt, double prediction_seconds,
    bool use_planned_trust, const std::array<double, kLegCount>* transfer_trust) {
  const auto& planned_contacts = support.contact;
  EstimatedState output;
  if (transfer_trust && std::any_of(transfer_trust->begin(), transfer_trust->end(),
      [](double trust) { return !std::isfinite(trust) || trust < 0.0 || trust > 1.0; })) {
    return output;
  }
  const double quaternion_norm = Eigen::Vector4d(imu.orientation_wxyz.data()).norm();
  if (!std::isfinite(quaternion_norm) || quaternion_norm < 1e-6) return output;
  for (size_t i=0;i<kJointCount;++i)
    if(joints.valid[i]<.5 || !std::isfinite(joints.position[i]) || !std::isfinite(joints.velocity[i])) return output;
  if (!imu.valid || !FiniteImuSample(imu) || !std::isfinite(dt) || dt <= 0.0 || dt > 0.1 ||
      !std::isfinite(prediction_seconds) || prediction_seconds < 0.0 ||
      prediction_seconds > kMaxImuOrientationPredictionSeconds) {
    return output;
  }

  const Eigen::Quaterniond sample_orientation = QuaternionFrom(imu);
  const Eigen::Matrix3d sample_rotation_world_from_body = sample_orientation.toRotationMatrix();
  const Eigen::Vector3d angular_body(
      imu.angular_velocity[0], imu.angular_velocity[1], imu.angular_velocity[2]);
  const double angular_speed = angular_body.norm();
  if (!std::isfinite(angular_speed)) return output;
  Eigen::Quaterniond orientation = sample_orientation;
  if (prediction_seconds > 0.0 && angular_speed > 0.0) {
    // Body-frame angular velocity acts on the right. Always propagate from
    // the original sample, never from the previous control cycle's estimate.
    orientation = (sample_orientation * Eigen::Quaterniond(Eigen::AngleAxisd(
        angular_speed * prediction_seconds, angular_body / angular_speed))).normalized();
  }
  const Eigen::Matrix3d rotation_world_from_body = orientation.toRotationMatrix();
  const Eigen::Vector3d euler_zyx =
      EulerZyxFromRotation(rotation_world_from_body);
  const Eigen::Vector3d angular_world = rotation_world_from_body * angular_body;

  const auto& model = pinocchio_interface_.getModel();
  auto& data = pinocchio_interface_.getData();
  ocs2::vector_t q = ocs2::vector_t::Zero(info_.generalizedCoordinatesNum);
  ocs2::vector_t v = ocs2::vector_t::Zero(info_.generalizedCoordinatesNum);
  q.segment<3>(3) = euler_zyx;
  v.segment<3>(3) =
      ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(
          euler_zyx, angular_world);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    q(6 + model_joint_slots_[i]) = joints.position[i];
    v(6 + model_joint_slots_[i]) = joints.velocity[i];
  }

  // 基座平移与线速度保持为零，保留实际姿态、角速度和关节状态。
  // 因此 FK 给出世界轴下的相对足端位置，以及转动/关节运动引起的速度。
  pinocchio::forwardKinematics(model, data, q, v);
  pinocchio::updateFramePlacements(model, data);

  std::array<Eigen::Vector3d, kLegCount> foot_in_world_at_origin{};
  std::array<Eigen::Vector3d, kLegCount> foot_velocity_at_origin{};
  // Explicit ContactSupport remains authoritative, including caller-supplied
  // rolling motion. Only the flat-ground planned-contact overload synthesizes it.
  auto center_velocity = support.center_velocity;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const auto frame_id = model.getFrameId(std::string(kFootFrameNames[leg]));
    foot_in_world_at_origin[leg] = data.oMf[frame_id].translation();
    const auto foot_motion = pinocchio::getFrameVelocity(
        model, data, frame_id, pinocchio::LOCAL_WORLD_ALIGNED);
    foot_velocity_at_origin[leg] = foot_motion.linear();
    output.foot_vertical.height_m[leg] = foot_in_world_at_origin[leg].z();
    output.foot_vertical.velocity_mps[leg] = foot_velocity_at_origin[leg].z();
    output.foot_vertical.horizontal_m[leg] = {
        foot_in_world_at_origin[leg].x(), foot_in_world_at_origin[leg].y()};
    output.foot_vertical.horizontal_velocity_mps[leg] = {
        foot_velocity_at_origin[leg].x(), foot_velocity_at_origin[leg].y()};
    if (use_planned_trust && planned_contacts[leg] && noise_.rolling_foot_radius_m > 0.0) {
      // With world-frame center-to-contact r=(0,0,-radius), a stationary
      // no-slip contact requires v_center + omega_foot x r = 0. The angular
      // velocity includes both base rotation and joints; base translation
      // being zero in this FK has no effect on it. Swing is not constrained.
      center_velocity[leg] = -foot_motion.angular().cross(
          Eigen::Vector3d(0.0, 0.0, -noise_.rolling_foot_radius_m));
    }
  }

  std::array<double, kLegCount> contact_trust;
  if (use_planned_trust &&
      (noise_.planned_contact_delay_s > 0.0 || noise_.planned_contact_ramp_s > 0.0)) {
    // Input validity and dt have already been checked. Rejected input cannot
    // consume a touchdown delay or silently advance its confidence schedule.
    AdvancePlannedContactTrust(planned_contacts, dt);
    contact_trust = planned_contact_trust_;
  } else {
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      contact_trust[leg] = planned_contacts[leg] ? 1.0 : 0.0;
    }
    if (use_planned_trust) planned_contact_trust_ = contact_trust;
  }
  if (transfer_trust) {
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      contact_trust[leg] = planned_contacts[leg] ? (*transfer_trust)[leg] : 0.0;
    }
    planned_contact_trust_ = contact_trust;
  }

  // 仅使用可信支撑面的足心高度初始化；未知时保留 Reset 的初始高度。
  if (!initialized_) {
    double height_sum = 0.0;
    int contact_count = 0;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      if (contact_trust[leg] > 0.0 && support.height_valid[leg]) {
        height_sum += support.foot_center_height[leg] - foot_in_world_at_origin[leg].z();
        ++contact_count;
      }
    }
    if (contact_count > 0) state_(2) = height_sum / contact_count;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      state_.segment<3>(6 + 3 * leg) =
          state_.head<3>() + foot_in_world_at_origin[leg];
      if (contact_trust[leg] > 0.0 && support.height_valid[leg]) {
        state_(6 + 3 * leg + 2) = support.foot_center_height[leg];
      }
    }
    initialized_ = true;
  }

  StateMatrix transition = StateMatrix::Identity();
  transition.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 18, 3> input = Eigen::Matrix<double, 18, 3>::Zero();
  input.block<3, 3>(0, 0) = 0.5 * dt * dt * Eigen::Matrix3d::Identity();
  input.block<3, 3>(3, 0) = dt * Eigen::Matrix3d::Identity();

  const Eigen::Vector3d acceleration_body(
      imu.linear_acceleration[0], imu.linear_acceleration[1],
      imu.linear_acceleration[2]);
  // IMU 输入是机体系比力，静止水平时 z 分量约为 +g；旋转后加入重力，
  // 得到世界系运动加速度。若上游已去重力，此处会重复补偿。
  // 比力属于原始采样姿态，不能用前推姿态重旋转，否则会制造虚假重力加速度。
  const Eigen::Vector3d acceleration_world =
      sample_rotation_world_from_body * acceleration_body + Eigen::Vector3d(0.0, 0.0, -9.81);

  StateVector predicted_state = transition * state_ + input * acceleration_world;
  for (size_t leg = 0; leg < kLegCount; ++leg) {
    if (!center_velocity[leg].allFinite()) return output;
    if (support.contact[leg])
      predicted_state.segment<3>(6 + 3 * leg) += dt * center_velocity[leg];
  }
  if (use_planned_trust) {
    std::array<FootContactObserver::Sample, kLegCount> samples{};
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      // Use the IMU prior, not a posterior already pulled towards zero
      // velocity by the very stance assumption being tested.
      const Eigen::Vector3d residual = predicted_state.segment<3>(3) +
          foot_velocity_at_origin[leg] - center_velocity[leg];
      const auto id = knee_ids_[leg];
      const auto& inertia = model.inertias[id];
      // The foot is rigidly attached to the calf. For this one-DoF joint
      // the gravity term is m*g times the CoM's vertical Jacobian entry.
      const Eigen::Vector3d axis = data.joints[id].S().matrix().bottomRows<3>().col(0);
      const double gravity_nm = 9.81 * inertia.mass() *
          (data.oMi[id].rotation() * axis.cross(inertia.lever())).z();
      samples[leg] = {predicted_state.z() + foot_in_world_at_origin[leg].z() -
                          flat_ground_foot_center_height_m_,
                      residual.z(), residual.head<2>().norm(),
                      joints.effort[leg * kJointsPerLeg + 2] - gravity_nm};
    }
    contact_observer_.Update(samples, planned_contacts, contact_trust, dt,
                             noise_.contact_velocity_weighting, transfer_trust != nullptr);
  } else {
    // Never carry a kinematic event across an explicit support override.
    contact_observer_.Reset();
  }

  StateMatrix process_noise = StateMatrix::Zero();
  process_noise.block<3, 3>(0, 0) =
      noise_.imu_position * dt / 20.0 * Eigen::Matrix3d::Identity();
  process_noise.block<3, 3>(3, 3) =
      noise_.imu_velocity * dt * 9.81 / 20.0 * Eigen::Matrix3d::Identity();
  process_noise.block<12, 12>(6, 6) =
      noise_.foot_process_position * dt *
      Eigen::Matrix<double, 12, 12>::Identity();

  // 支撑足速度观测：v_base = v_center - v_foot_relative；默认点足 v_center=0。
  // 摆动/触地延迟仍由原协方差降低权重；未知支撑高度不构成高度观测。
  ObservationCovariance measurement_noise = ObservationCovariance::Zero();
  ObservationVector measurement = ObservationVector::Zero();
  auto observation = observation_model_;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    // Keep the scheduled covariance for every row. Only velocity can
    // receive an additional bounded innovation-dependent multiplier.
    const double scale = contact_trust[leg] >= 1.0 ? 1.0 :
        (contact_trust[leg] <= 0.0 ? noise_.swing_covariance_scale :
         1.0 + (1.0 - contact_trust[leg]) * (noise_.swing_covariance_scale - 1.0));
    process_noise.block<3, 3>(6 + 3 * leg, 6 + 3 * leg) *= scale;
    measurement_noise.block<3, 3>(3 * leg, 3 * leg) =
        scale * noise_.foot_sensor_position * Eigen::Matrix3d::Identity();
    measurement_noise.block<3, 3>(12 + 3 * leg, 12 + 3 * leg) =
        scale * noise_.foot_sensor_velocity * Eigen::Matrix3d::Identity();
    if (use_planned_trust) {
      measurement_noise.block<3, 3>(12 + 3 * leg, 12 + 3 * leg) *=
          contact_observer_.report().velocity_noise_scale[leg];
    }
    measurement_noise(24 + leg, 24 + leg) =
        scale * noise_.foot_height;
    measurement.segment<3>(3 * leg) = -foot_in_world_at_origin[leg];
    measurement.segment<3>(12 + 3 * leg) = center_velocity[leg] - foot_velocity_at_origin[leg];
    measurement(24 + leg) = support.foot_center_height[leg];
    if (contact_trust[leg] <= 0.0 || !support.height_valid[leg]) {
      observation.row(24 + leg).setZero();
      measurement(24 + leg) = 0.;
    }
  }

  const StateMatrix predicted_covariance =
      transition * covariance_ * transition.transpose() + process_noise;
  const ObservationCovariance innovation_covariance =
      observation * predicted_covariance * observation.transpose() +
      measurement_noise;
  // Materialize before the temporary LDLT decomposition is destroyed. An
  // `auto` expression retains references and evaluates them on later lines.
  const Eigen::Matrix<double, 18, 28> kalman_gain =
      predicted_covariance * observation.transpose() *
      innovation_covariance.ldlt().solve(ObservationCovariance::Identity());
  state_ = predicted_state +
           kalman_gain * (measurement - observation * predicted_state);
  covariance_ =
      (StateMatrix::Identity() - kalman_gain * observation) *
      predicted_covariance;
  // Confirmed, non-slipping support anchors fix the local horizontal gauge.
  // They are captured from estimated FK at contact, never from a new map pose.
  // The legacy planned-contact overload supplies no anchors and is unchanged.
  for (size_t leg = 0; leg < kLegCount; ++leg) {
    if (!support.contact[leg] || !support.anchor_valid[leg] ||
        !support.anchor_position[leg].allFinite()) continue;
    Eigen::Matrix<double, 2, 18> h = Eigen::Matrix<double, 2, 18>::Zero();
    h.block<2, 2>(0, 6 + 3 * leg).setIdentity();
    const Eigen::Matrix2d r = 1e-6 * Eigen::Matrix2d::Identity();
    const Eigen::Matrix2d innovation = h * covariance_ * h.transpose() + r;
    const Eigen::Matrix<double, 18, 2> gain = covariance_ * h.transpose() *
        innovation.ldlt().solve(Eigen::Matrix2d::Identity());
    state_ += gain * (support.anchor_position[leg].head<2>() - h * state_);
    const StateMatrix correction = StateMatrix::Identity() - gain * h;
    covariance_ = correction * covariance_ * correction.transpose() + gain * r * gain.transpose();
  }
  // 消除浮点运算造成的非对称项，便于后续创新协方差的 LDLT 分解。
  covariance_ = (0.5 * (covariance_ + covariance_.transpose())).eval();

  output.position = state_.head<3>();
  output.velocity_world = state_.segment<3>(3);
  output.euler_zyx = euler_zyx;
  output.angular_velocity_world = angular_world;
  output.stamp_seconds = imu.stamp_seconds;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    output.foot_position_world[leg] = state_.segment<3>(6 + 3 * leg);
  }
  output.valid = state_.allFinite() && covariance_.allFinite();
  output.foot_vertical.valid = output.valid;
  output.foot_vertical.horizontal_valid = output.valid;
  return output;
}

}  // namespace custom_dog_control
