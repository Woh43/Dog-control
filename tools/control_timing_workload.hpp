#pragma once

// Numerical shadow workload with no actuator command API.
#include "custom_dog_control/nmpc/NmpcBackend.hpp"
#include "timing_backend_hooks.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <thread>
#include <time.h>

namespace timing_probe {
namespace dog = custom_dog_control;
inline std::int64_t NowNs() {
  timespec value{};
  if (clock_gettime(CLOCK_MONOTONIC, &value)) throw std::runtime_error("CLOCK_MONOTONIC failed");
  return std::int64_t(value.tv_sec) * 1000000000LL + value.tv_nsec;
}

struct ControlStep {
  std::int64_t start_ns = 0, estimator_start_ns = 0, estimator_end_ns = 0;
  std::int64_t observation_end_ns = 0, policy_end_ns = 0, wbc_end_ns = 0, end_ns = 0;
  std::uint64_t policy_sequence = 0;
  std::size_t policy_mode = dog::kStanceMode;
  double policy_age_ms = -1, mpc_solve_ms = -1, wbc_solve_ms = -1;
  bool estimate_valid = false, policy_valid = false, policy_fresh = false;
  bool wbc_executed = false, wbc_valid = false, solver_healthy = false, new_policy = false;
  WbcProbeResult wbc_probe;
};

class ControlWorkload {
 public:
  explicit ControlWorkload(const std::filesystem::path& root, double mpc_hz_override = 0.0,
                           int mpc_threads_override = 0, bool deterministic_replay = false) {
    const auto package = root / "src/custom_dog_control";
    auto doc = YAML::LoadFile((package / "config/controllers.yaml").string());
    const auto real = YAML::LoadFile((package / "config/real_controller.yaml").string());
    for (const auto& node : real) {
      const auto key = node.first.as<std::string>();
      for (const auto& item : node.second["ros__parameters"])
        doc[key]["ros__parameters"][item.first.as<std::string>()] = item.second;
    }
    p_ = doc["nmpc_wbc_controller"]["ros__parameters"];
    if (p_["use_sim_time"].as<bool>()) throw std::runtime_error("shadow workload requires real configuration");
    config_.use_sim_time = deterministic_replay;
    config_.task_file = p_["task_file"].as<std::string>("");
    if (config_.task_file.empty()) config_.task_file = (package / "config/nmpc/task.info").string();
    config_.reference_file = (package / "config/nmpc/reference.info").string();
    config_.urdf_file = (root / "src/custom_dog_description/urdf/custom_dog.urdf").string();
    config_.frequency_hz = p_["mpc_frequency_hz"].as<double>();
    if (const auto cost = p_["mpc_use_friction_cone_cost"]) config_.use_friction_cone_cost = cost.as<bool>();
    // Test-only override: never rewrite source/installed controller configuration.
    if (mpc_hz_override > 0.0) config_.frequency_hz = mpc_hz_override;
    config_.solver_threads = mpc_threads_override > 0
        ? mpc_threads_override : p_["mpc_solver_threads"].as<int>();
    config_.trot_period_s = p_["trot_period_s"].as<double>();
    config_.trot_double_support_s = Read("trot_double_support_s", dog::kTrotDoubleSupportSeconds);
    config_.contact_force_ramp_s = Read("wbc_contact_force_ramp_s", 0.0);
    config_.max_contact_force_feedback_az_mps2 = Read("wbc_max_contact_force_feedback_az_mps2", 0.);
    config_.limit_trot_contact_reference = p_["wbc_limit_trot_contact_reference"].as<bool>(false) ||
        config_.max_contact_force_feedback_az_mps2 > 0.;
    config_.redistribute_trot_load = p_["wbc_redistribute_trot_load"].as<bool>(false);
    config_.nominal_height_m = p_["nominal_height_m"].as<double>();
    config_.max_hip_angle_rad = p_["locomotion_max_hip_angle_rad"].as<double>();
    config_.joint_limit_margin_rad = p_["locomotion_joint_limit_margin_rad"].as<double>();
    config_.max_cross_track_error_m = p_["nmpc_cross_track_position_error_limit_m"].as<double>();
    config_.joint_velocity_acceleration_limit = p_["wbc_joint_velocity_acceleration_limit"].as<double>();
    config_.max_nominal_height_correction_mps2 = p_["wbc_nominal_height_correction_limit_mps2"].as<double>();
    config_.use_joint_acceleration_decision = p_["wbc_use_joint_acceleration_decision"].as<bool>();
    config_.contact_normal_force_weight = p_["wbc_contact_normal_force_weight"].as<double>(-1.0);
    config_.support_torque_continuity_weight = Read("wbc_support_torque_continuity_weight", 0.0);
    config_.nominal_joint_reference = p_["wbc_nominal_joint_reference"].as<bool>();
    config_.host_total_torque_command = p_["host_total_torque_command"].as<bool>();
    config_.motor_pd_window_model.horizon_seconds = p_["motor_pd_budget_horizon_s"].as<double>();
    config_.motor_pd_window_model.nominal_time_seconds = p_["motor_pd_nominal_execution_time_s"].as<double>();
    const auto acceleration = p_["motor_pd_assumed_acceleration_rad_s2"]
        ? p_["motor_pd_assumed_acceleration_rad_s2"].as<std::vector<double>>()
        : std::vector<double>{100.0};
    if (acceleration.size() != 1 && acceleration.size() != 3 && acceleration.size() != 12)
      throw std::runtime_error("invalid acceleration bound count");
    const auto nominal = p_["nominal_joint_positions"].as<std::vector<double>>();
    if (nominal.size() != dog::kJointCount) throw std::runtime_error("invalid nominal joint count");
    std::copy(nominal.begin(), nominal.end(), config_.nominal_joint_positions.begin());
    for (std::size_t i = 0; i < dog::kJointCount; ++i) {
      config_.motion_joint_kp[i] = p_[i % 3 == 0 ? "wbc_hip_stiffness" :
          i % 3 == 1 ? "wbc_joint_stiffness" : "wbc_calf_stiffness"].as<double>();
      config_.motor_pd_window_model.assumed_acceleration_bound_rad_s2[i] = acceleration[i % acceleration.size()];
    }
    config_.motion_joint_kd = p_["wbc_joint_damping"].as<double>();
  }

  void Initialize(const dog::ImuSample* initial_imu = nullptr) {
    Configure();
    dog::EstimatorNoise noise;
    noise.planned_contact_delay_s = Read("estimator_planned_contact_delay_s", 0.0);
    noise.planned_contact_ramp_s = Read("estimator_planned_contact_ramp_s", 0.0);
    noise.rolling_foot_radius_m = Read("estimator_rolling_foot_radius_m", 0.0);
    estimator_ = std::make_unique<dog::KinematicStateEstimator>(backend_.pinocchioInterface(), backend_.modelInfo(), noise);
    estimator_->Reset(config_.nominal_height_m);
    imu_.valid = true;
    imu_.linear_acceleration = {0., 0., 9.81};
    // Anchor the isolated world's heading to the real initial attitude in the
    // IMU phase; avoid an artificial yaw jump from the synthetic warmup pose.
    if (initial_imu) imu_ = *initial_imu;
    for (int i = 0; i < 100; ++i) {
      joints_.stamp_seconds = imu_.stamp_seconds = NowNs() * 1e-9;
      estimator_->Update(joints_, imu_, dog::ContactFlags(dog::kStanceMode), 0.001);
    }
    epoch_ns_ = NowNs();
    backend_.Start();
    const auto deadline = NowNs() + 30000000000LL;
    while (NowNs() < deadline) {
      auto result = Step(0.002);
      if (result.wbc_probe.compared && !result.wbc_probe.comparison_ok)
        throw std::runtime_error("shadow WBC cold/hot comparison failed during warmup");
      if (result.wbc_valid && result.policy_fresh && result.solver_healthy) return;
      if (!result.solver_healthy) throw std::runtime_error(backend_.lastError());
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    throw std::runtime_error("shadow NMPC/WBC warmup timed out");
  }

  void BeginTrot() {
    trot_ = true;
    backend_.RequestGait(true);
  }

  // A solve starts only after its fixed model-time observation has been sent.
  // Consume that policy before advancing the model clock, keeping the SQP input
  // and warm-start sequence independent of relative benchmark runtimes.
  void Replay(std::size_t solves, std::ostream& output) {
    Configure();
    output << "solve,model_time_s,solve_ms,policy_mode,next_contact_mode,time_to_contact_change_s,"
              "nominal_forces_valid";
    for (std::size_t i = 0; i < dog::kCentroidalStateDim; ++i) output << ",state_" << i;
    for (std::size_t i = 0; i < dog::kCentroidalInputDim; ++i) output << ",input_" << i;
    for (std::size_t i = 0; i < 3 * dog::kLegCount; ++i) output << ",nominal_contact_force_" << i;
    output << '\n';
    dog::EstimatedState estimate;
    estimate.valid = true;
    dog::PolicySample policy;
    bool saw_fr_rl = false;
    bool saw_fl_rr = false;
    const double period = 1.0 / config_.frequency_hz;
    for (std::size_t solve = 0; solve < solves; ++solve) {
      const double time = solve * period;
      const double motion_time = std::max(0.0, time - 0.3);
      estimate.position << 0.08 * motion_time, 0.01 * std::sin(motion_time),
          config_.nominal_height_m + 0.005 * std::sin(2.0 * motion_time);
      estimate.euler_zyx << 0.015 * std::sin(motion_time), 0.0, 0.0;
      if (time >= 0.3) {
        estimate.velocity_world << 0.08, 0.01 * std::cos(motion_time), 0.01 * std::cos(2.0 * motion_time);
        estimate.angular_velocity_world.z() = 0.015 * std::cos(motion_time);
        if (!trot_) BeginTrot();
        // Stage the reference before publishing the wake-up observation.
        backend_.SetVelocityCommand(TrotCommand());
      }
      estimate.stamp_seconds = joints_.stamp_seconds = time;
      backend_.UpdateObservation(estimate, joints_, time, policy.mode);
      if (solve == 0) {
        backend_.SetVelocityCommand(dog::VelocityCommand{}, true, true);
        backend_.RequestGait(false);
        backend_.Start();
      }
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (backend_.solverHealthy() && std::chrono::steady_clock::now() < deadline) {
        if (backend_.EvaluatePolicy(time, policy) && policy.sequence == solve + 1) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if (policy.sequence != solve + 1 || !backend_.solverHealthy())
        throw std::runtime_error("replay policy missing or out of sequence: " + backend_.lastError());
      saw_fr_rl = saw_fr_rl || policy.mode == dog::kTrotFrRlMode;
      saw_fl_rr = saw_fl_rr || policy.mode == dog::kTrotFlRrMode;
      output << solve << ',' << time << ',' << policy.solve_time_ms << ',' << policy.mode << ','
             << policy.next_contact_mode << ',' << policy.time_to_contact_change_s << ','
             << policy.nominal_contact_forces_valid;
      for (double value : policy.state) output << ',' << value;
      for (double value : policy.input) output << ',' << value;
      for (double value : policy.nominal_contact_forces) output << ',' << value;
      output << '\n';
    }
    backend_.Stop();
    if (!saw_fr_rl || !saw_fl_rr)
      throw std::runtime_error("replay did not reach both Trot diagonals");
  }

  ControlStep Step(double dt, const dog::ImuSample* received_imu = nullptr) {
    ControlStep sample;
    sample.start_ns = NowNs();
    const double t = (sample.start_ns - epoch_ns_) * 1e-9;
    dt = std::clamp(dt, 0.0001, 0.02);  // same integration bounds as production
    joints_.stamp_seconds = sample.start_ns * 1e-9;
    dog::ImuSample input = received_imu ? *received_imu : imu_;
    if (!received_imu) input.stamp_seconds = joints_.stamp_seconds;
    sample.estimator_start_ns = NowNs();
    const auto estimate = estimator_->Update(joints_, input, dog::ContactFlags(planned_mode_), dt);
    sample.estimator_end_ns = NowNs();
    sample.estimate_valid = estimate.valid;
    if (estimate.valid) {
      auto measured = backend_.UpdateObservation(estimate, joints_, t, planned_mode_);
      if (!target_ready_) {
        backend_.SetVelocityCommand(dog::VelocityCommand{}, true, true);
        backend_.RequestGait(false);
        target_ready_ = true;
      }
      if (trot_) backend_.SetVelocityCommand(TrotCommand());
      sample.observation_end_ns = NowNs();
      dog::PolicySample policy;
      sample.policy_valid = backend_.EvaluatePolicy(t, policy);
      if (sample.policy_valid) planned_mode_ = policy.mode;
      sample.policy_mode = planned_mode_;
      sample.policy_age_ms = backend_.policyAgeSeconds(t) * 1000;
      sample.policy_sequence = policy.sequence;
      sample.policy_fresh = sample.policy_valid && sample.policy_age_ms <= 2000.0 / config_.frequency_hz;
      sample.new_policy = sample.policy_valid && policy.sequence != last_sequence_;
      if (sample.new_policy) last_sequence_ = policy.sequence;
      sample.mpc_solve_ms = policy.solve_time_ms;
      sample.policy_end_ns = NowNs();
      if (sample.policy_fresh) {
        sample.wbc_executed = true;
        const auto output = backend_.ComputeWbc(policy, measured, dt);
        sample.wbc_valid = output.valid;
        sample.wbc_solve_ms = output.solve_time_ms;
        sample.wbc_probe = last_wbc_probe;
        sample.wbc_end_ns = NowNs();
        // output.command is deliberately discarded; it cannot leave this API.
      }
    }
    sample.solver_healthy = backend_.solverHealthy();
    sample.end_ns = NowNs();
    return sample;
  }

  void Stop() { backend_.Stop(); }
  const dog::NmpcBackendConfig& config() const { return config_; }
 private:
  void Configure() {
    NmpcConstructionAffinity affinity;
    const auto validation = backend_.Configure(config_);
    affinity.Restore();
    if (!validation.ok) throw std::runtime_error(validation.Summary());
    joints_.position = config_.nominal_joint_positions;
    joints_.valid.fill(1.0);
    joints_.temperature.fill(25.0);
    joints_.stamp_valid = true;
  }

  static dog::VelocityCommand TrotCommand() {
    dog::VelocityCommand command;
    command.vx = 0.15;
    command.active = true;
    return command;
  }

  double Read(const char* key, double fallback) const { return p_[key] ? p_[key].as<double>() : fallback; }
  YAML::Node p_;
  dog::NmpcBackendConfig config_;
  dog::NmpcBackend backend_;
  std::unique_ptr<dog::KinematicStateEstimator> estimator_;
  dog::JointSample joints_;
  dog::ImuSample imu_;
  std::int64_t epoch_ns_ = 0;
  std::uint64_t last_sequence_ = 0;
  std::size_t planned_mode_ = dog::kStanceMode;
  bool target_ready_ = false;
  bool trot_ = false;
};
}  // namespace timing_probe
