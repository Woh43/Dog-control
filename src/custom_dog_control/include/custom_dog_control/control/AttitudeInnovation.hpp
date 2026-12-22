#pragma once
#include <Eigen/Geometry>
#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {
// Rate-limit only the correction to gyro propagation on a new AHRS stamp.
// Never refresh a timestamp here. Invalid samples go to the normal safety path.
class AttitudeInnovation {
 public:
  void Reset() { initialized_ = false; residual_rad = 0.; }
  ImuSample Apply(ImuSample s, double rate_rad_s) {
    const auto& v = s.orientation_wxyz;
    const Eigen::Quaterniond raw(v[0],v[1],v[2],v[3]);
    if (!(rate_rad_s > 0) || !s.valid || !FiniteImuSample(s) ||
        !std::isfinite(s.stamp_seconds) || std::abs(raw.norm()-1.) > 0.01) {
      Reset();
      return s;
    }
    const double dt = s.stamp_seconds - stamp_;
    if (!initialized_ || dt < 0. || dt > .02) {
      q_ = raw.normalized();
      residual_rad = 0.;
    } else if (dt > 0.) {
      const Eigen::Vector3d w(s.angular_velocity.data());
      const Eigen::Vector3d step = 0.5 * dt * (w + last_w_);
      if (step.norm() > 1e-12)
        q_ = q_ * Eigen::Quaterniond(Eigen::AngleAxisd(step.norm(), step.normalized()));
      Eigen::AngleAxisd correction(q_.conjugate()*raw.normalized());
      residual_rad = correction.angle();
      correction.angle() = std::min(residual_rad, rate_rad_s*dt);
      q_ = (q_*Eigen::Quaterniond(correction)).normalized();
    }
    last_w_ = Eigen::Vector3d(s.angular_velocity.data());
    initialized_ = true;
    stamp_ = s.stamp_seconds;
    s.orientation_wxyz = {q_.w(), q_.x(), q_.y(), q_.z()};
    return s;
  }
  double residual_rad = 0.;
 private:
  bool initialized_ = false;
  double stamp_ = 0.;
  Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d last_w_ = Eigen::Vector3d::Zero();
};
}  // namespace custom_dog_control
