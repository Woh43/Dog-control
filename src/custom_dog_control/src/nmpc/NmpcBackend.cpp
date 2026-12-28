#include "custom_dog_control/nmpc/NmpcBackend.hpp"
#include "custom_dog_control/nmpc/ModelCache.hpp"
#include "custom_dog_control/nmpc/TouchdownCost.hpp"
#include "custom_dog_control/nmpc/StopLandingReference.hpp"
#include "custom_dog_control/diagnostics/PolicyReferenceTrace.hpp"
#include "custom_dog_control/diagnostics/CycleTrace.hpp"
#include "custom_dog_control/diagnostics/WbcReplayRecord.hpp"
#include "custom_dog_control/control/TrotLoadTransfer.hpp"
#include "custom_dog_control/control/Handoff.hpp"
#include "custom_dog_control/control/TrotFeedforwardTransition.hpp"
#include "custom_dog_control/control/RealtimeScheduling.hpp"
#include <pinocchio/algorithm/kinematics.hpp>
#include "custom_dog_control/control/ContactForceRamp.hpp"
#include "custom_dog_control/control/ContactForceReference.hpp"
#include "custom_dog_control/control/GaitTransitionTiming.hpp"
#include "custom_dog_control/control/JointVelocityReferenceLimiter.hpp"
#include "custom_dog_control/control/NominalJointReference.hpp"
#include "custom_dog_control/control/StanceJointReference.hpp"
#include "custom_dog_control/control/SwingCalfBrake.hpp"
#include "custom_dog_control/control/RearTouchdownHandoff.hpp"
#include "custom_dog_control/control/StanceLoadBalance.hpp"
#include "custom_dog_control/control/BoundedCrossTrackAnchor.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <future>
#include <cstdio>
#include <filesystem>
#include <sys/file.h>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/model.hpp>
#include <legged_wbc/WeightedWbc.h>
#include <legged_interface/LeggedInterface.h>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_sqp/SqpMpc.h>

#ifdef CUSTOM_DOG_TIMING_PROBE
#include "timing_backend_hooks.hpp"
#endif

namespace custom_dog_control {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;

std::optional<ContactForces> BalancePlantedFrontLoad(
    const StanceFeet& feet, const ContactForces& original,
    const std::array<double, kLegCount>& limits, double friction) {
  Eigen::Matrix<double, 3, kLegCount> moment;
  Eigen::Vector3d equilibrium = Eigen::Vector3d::Zero();
  double original_front = 0.0;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const auto [x, y, z] = feet[leg];
    const std::size_t i = 3 * leg;
    moment.col(leg) << 1.0, y, -x;
    equilibrium(0) += original[i + 2];
    equilibrium(1) += z * original[i + 1];
    equilibrium(2) -= z * original[i];
    if (leg < 2) original_front += original[i + 2];
  }
  // Keep the policy's net force, with vertical forces that balance the
  // roll/pitch moments of its tangential forces about the modeled COM.
  const Eigen::Matrix3d normal = moment * moment.transpose();
  if (!(normal.determinant() > 1e-6)) return std::nullopt;
  const Eigen::Matrix<double, kLegCount, 1> loads =
      moment.transpose() * normal.ldlt().solve(equilibrium);
  if (!loads.allFinite() || !(loads.head<2>().sum() > original_front)) return std::nullopt;
  ContactForces balanced = original;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const std::size_t i = 3 * leg;
    if (!(loads(leg) >= 0.0 && loads(leg) <= limits[leg] &&
          std::max(std::abs(original[i]), std::abs(original[i + 1])) <= friction * loads(leg))) {
      return std::nullopt;
    }
    balanced[i + 2] = loads(leg);
  }
  return balanced;
}

// The pinned upstream constructor only loads settings. Namespace its AD cache
// before setupOptimalControlProblem can load any generated model libraries.
class ModelCachedLeggedInterface final : public legged::LeggedInterface {
 public:
  void addTouchdownCost(const std::shared_ptr<const TouchdownTargets>& targets, double weight) {
    problemPtr_->preJumpCostPtr->add("nominalTouchdown",
        std::make_unique<TouchdownCost>(getPinocchioInterface(), getReferenceManagerPtr(), targets, weight));
  }

  void SetupModel(const NmpcBackendConfig& config, bool tuning) {
    // Serialize only AD setup per fingerprint, not simulator launch or solving.
    std::unique_ptr<std::FILE, decltype(&std::fclose)> lock(nullptr, &std::fclose);
    if (tuning) {
      const auto& directory = modelSettings_.modelFolderCppAd;
      std::filesystem::create_directories(directory);
      lock.reset(std::fopen((directory + ".lock").c_str(), "ae"));
      if (!lock || ::flock(::fileno(lock.get()), LOCK_EX) != 0) {
        throw std::runtime_error("cannot lock simulation tuning model cache");
      }
    }
    setupOptimalControlProblem(config.task_file, config.urdf_file, config.reference_file, false);
  }

  ModelCachedLeggedInterface(const std::string& task_file,
                            const std::string& urdf_file,
                            const std::string& reference_file,
                            bool use_friction_cone_cost, bool tuning)
#ifdef CUSTOM_DOG_TIMING_PROBE
      : legged::LeggedInterface(task_file, urdf_file, reference_file, !use_friction_cone_cost,
                               timing_probe::backend_options.shared_foot_kinematics) {
#else
      : legged::LeggedInterface(task_file, urdf_file, reference_file, !use_friction_cone_cost) {
#endif
    const char* cache_override = std::getenv("CUSTOM_DOG_CPPAD_CACHE_DIR");
    const std::string cache_base =
        cache_override && *cache_override ? cache_override : modelSettings_.modelFolderCppAd;
    modelSettings_.modelFolderCppAd = ModelCacheDirectory(
        cache_base, urdf_file, task_file, reference_file, tuning);
    std::cerr << "[custom_dog_control] CppAD cache: "
              << modelSettings_.modelFolderCppAd << std::endl;
    std::cerr << "[custom_dog_control] Preparing NMPC/WBC model libraries. "
                 "First initialization may compile native code; wait for 'CppAD models ready'."
              << std::endl;
  }
};

double SteadyNowSeconds() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// 控制线程只提交步态意图；求解器在 preSolverRun 的同步点修改接触计划。
// 请求是最新值语义，不承诺逐个执行短时间内连续到来的切换。
class GaitCommandModule final : public ocs2::SolverSynchronizedModule, public ocs2::MrtObserver {
 public:
  explicit GaitCommandModule(
      std::shared_ptr<ocs2::legged_robot::SwitchedModelReferenceManager> reference_manager,
      double period_s, double double_support_s)
      : reference_manager_(std::move(reference_manager)), period_s_(period_s),
        double_support_s_(double_support_s) {}

  void Request(GaitRequest request, bool force = false) {
    if (!force && SameGaitRequest(requested_.load(std::memory_order_acquire), request)) return;
    requested_.store(request, std::memory_order_release);
    pending_.store(true, std::memory_order_release);
  }

  void preSolverRun(
      ocs2::scalar_t init_time, ocs2::scalar_t final_time,
      const ocs2::vector_t&,
      const ocs2::ReferenceManagerInterface&) override {
    if (!pending_.exchange(false, std::memory_order_acq_rel)) {
      return;
    }
    const auto request = requested_.load(std::memory_order_acquire);
    const bool trot = IsTrotRequest(request);
    const auto& active_schedule = reference_manager_->getGaitTimingSchedule();
    // 沿用内部步态边界，包括未发送给求解器的站立节拍。
    const auto next_event = std::upper_bound(
        active_schedule.eventTimes.begin(), active_schedule.eventTimes.end(),
        init_time + 1e-6);
    const std::size_t next_event_index = static_cast<std::size_t>(
        std::distance(active_schedule.eventTimes.begin(), next_event));
    std::size_t first_diagonal = request == GaitRequest::TrotFlRr ? kTrotFlRrMode : kTrotFrRlMode;
    if (next_event != active_schedule.eventTimes.end()) {
      for (std::size_t i = next_event_index + 1;
           i < active_schedule.modeSequence.size(); ++i) {
        if (IsTrotMode(active_schedule.modeSequence[i])) {
          first_diagonal = active_schedule.modeSequence[i];
          break;
        }
      }
    }
    const auto contact_schedule =
        MakeTrotContactSchedule(period_s_, double_support_s_, first_diagonal);
    const ocs2::legged_robot::ModeSequenceTemplate gait =
        !trot
            ? ocs2::legged_robot::ModeSequenceTemplate(
                  {0.0, period_s_}, {kStanceMode})
            : ocs2::legged_robot::ModeSequenceTemplate(
                  contact_schedule.times, contact_schedule.modes);
    const double transition_start = GaitTransitionTime(request, next_event_index,
        active_schedule.eventTimes, active_schedule.modeSequence, init_time, final_time);
    reference_manager_->getGaitSchedule()->insertModeSequenceTemplate(gait, transition_start, final_time);
  }

  void BeginSolve() {
    solving_ = {diagnostics::TraceSteadyNs(), 0, 0};
    started_.store(solving_.start, std::memory_order_release);
  }
  void postSolverRun(const ocs2::PrimalSolution&) override {
    solving_.end = diagnostics::TraceSteadyNs();
    ended_.store(solving_.end, std::memory_order_release);
  }
  // Both MRT callbacks execute under the existing buffer mutex. Keep the
  // metadata with the swapped solution even when the solver laps the reader.
  void modifyBufferedSolution(const ocs2::CommandData&, ocs2::PrimalSolution&) override {
    buffered_ = solving_;
    buffered_.publish = diagnostics::TraceSteadyNs();
    published_.store(buffered_.publish, std::memory_order_release);
  }
  void modifyActiveSolution(const ocs2::CommandData&, ocs2::PrimalSolution&) override {
    active_ = buffered_;
    received_ = diagnostics::TraceSteadyNs();
  }
  void Trace(diagnostics::ControllerCycleRecord& record) const {
    record.solve_start_ns = active_.start;
    record.solve_end_ns = active_.end;
    record.policy_publish_ns = active_.publish;
    record.policy_receive_ns = received_;
    record.latest_publish_ns = published_.load(std::memory_order_acquire);
    record.latest_solve_end_ns = ended_.load(std::memory_order_acquire);
    record.latest_solve_start_ns = started_.load(std::memory_order_acquire);
  }

 private:
  struct Stamps { std::uint64_t start{}, end{}, publish{}; };
  Stamps solving_, buffered_, active_;
  std::uint64_t received_{};
  std::atomic<std::uint64_t> started_{0}, ended_{0}, published_{0};
  std::shared_ptr<ocs2::legged_robot::SwitchedModelReferenceManager> reference_manager_;
  const double period_s_;
  const double double_support_s_;
  std::atomic<GaitRequest> requested_{GaitRequest::Stance};
  std::atomic_bool pending_{true};
};

}  // namespace

class NmpcBackend::Impl {
 public:
  ~Impl() { Stop(); }

  ModelValidationResult Configure(const NmpcBackendConfig& new_config) {
    Stop();
    previous_wbc_reference_valid = false;
    config = new_config;
    try {
      if (!std::isfinite(config.frequency_hz) || config.frequency_hz <= 0.0 ||
          config.solver_threads < 0 || config.solver_threads > 8) {
        throw std::invalid_argument("invalid MPC frequency or thread count");
      }
      if (!std::isfinite(config.trot_period_s) || config.trot_period_s < 0.2 ||
          config.trot_period_s > 2.0) {
        throw std::invalid_argument("trot_period_s must be in [0.2, 2.0]");
      }
      MakeTrotContactSchedule(
          config.trot_period_s, config.trot_double_support_s, kTrotFrRlMode);
      if (!std::isfinite(config.max_cross_track_error_m) ||
          config.max_cross_track_error_m < 0.0 ||
          config.max_cross_track_error_m > 0.10) {
        throw std::invalid_argument("nmpc_cross_track_position_error_limit_m must be in [0, 0.10]");
      }
      if (!std::isfinite(config.trot_feedforward_transition_s) ||
          config.trot_feedforward_transition_s < 0. || config.trot_feedforward_transition_s > .020) {
        throw std::invalid_argument("trot_feedforward_transition_s must be in [0, 0.020]");
      }
      if (!std::isfinite(config.contact_force_ramp_s) ||
          config.contact_force_ramp_s < 0.0 || config.contact_force_ramp_s > 1.0) {
        throw std::invalid_argument("wbc_contact_force_ramp_s must be in [0, 1]");
      }
      if (!std::isfinite(config.max_contact_force_feedback_az_mps2) ||
          config.max_contact_force_feedback_az_mps2 < 0.0) {
        throw std::invalid_argument("WBC vertical force feedback budget must be finite and nonnegative");
      }
      config.limit_trot_contact_reference |= config.max_contact_force_feedback_az_mps2 > 0.0;
      contact_force_ramp.Reset();
      if (!std::isfinite(config.joint_velocity_acceleration_limit) ||
          config.joint_velocity_acceleration_limit < 0.0 ||
          config.joint_velocity_acceleration_limit > 5000.0 ||
          !std::isfinite(config.max_nominal_height_correction_mps2) ||
          config.max_nominal_height_correction_mps2 < 0.0 ||
          config.max_nominal_height_correction_mps2 > 5.0) {
        throw std::invalid_argument("invalid WBC reference or PD-reservation configuration");
      }
      if (!(config.handoff_preview_s >= 0. && config.handoff_preview_s <= 0.04 &&
            config.handoff_force_rate_weight >= 0. && config.handoff_force_rate_weight <= 1. &&
            config.handoff_torque_weight >= 0. && config.handoff_torque_weight <= 10. &&
            config.handoff_curve_blend >= 0. && config.handoff_curve_blend <= 1.)) {
        throw std::invalid_argument("Invalid WBC handoff weight or curve blend");
      }
      handoff_enabled = config.handoff_force_rate_weight > 0. || config.handoff_torque_weight > 0. ||
          config.handoff_curve_blend > 0.;
      if (!std::isfinite(config.support_torque_continuity_weight) || config.support_torque_continuity_weight < 0.0 ||
          config.support_torque_continuity_weight > legged::WeightedWbc::maxSupportTorqueContinuityWeight) {
        throw std::invalid_argument("wbc_support_torque_continuity_weight must be in [0, 10]");
      }
      if (config.swing_calf_brake && config.joint_velocity_acceleration_limit <= 0.) {
        throw std::invalid_argument("swing calf braking needs a positive joint velocity acceleration limit");
      }
      if (!std::isfinite(config.motor_pd_window_model.horizon_seconds) ||
          config.motor_pd_window_model.horizon_seconds < 0.0 ||
          config.motor_pd_window_model.horizon_seconds > 0.1 ||
          !std::isfinite(config.motor_pd_window_model.nominal_time_seconds) ||
          config.motor_pd_window_model.nominal_time_seconds < 0.0 ||
          config.motor_pd_window_model.nominal_time_seconds > config.motor_pd_window_model.horizon_seconds ||
          !std::isfinite(config.motion_joint_kd) || config.motion_joint_kd < 0.0 ||
          config.motion_joint_kd > 10.0) {
        throw std::invalid_argument("invalid motor PD window or damping");
      }
      if (config.host_total_torque_command &&
          (config.motor_pd_window_model.horizon_seconds != 0.0 ||
           config.motor_pd_window_model.nominal_time_seconds != 0.0)) {
        throw std::invalid_argument(
            "host total-torque command requires zero motor-PD window and execution center");
      }
      for (std::size_t i = 0; i < kJointCount; ++i) {
        if (!std::isfinite(config.motion_joint_kp[i]) || config.motion_joint_kp[i] < 0.0 ||
            config.motion_joint_kp[i] > 200.0 ||
            !std::isfinite(config.motor_pd_window_model.assumed_acceleration_bound_rad_s2[i]) ||
            config.motor_pd_window_model.assumed_acceleration_bound_rad_s2[i] < 0.0 ||
            config.motor_pd_window_model.assumed_acceleration_bound_rad_s2[i] > 5000.0) {
          throw std::invalid_argument("invalid motor PD gain or acceleration assumption");
        }
      }
      const auto model_prepare_start = std::chrono::steady_clock::now();
      const auto* reuse = std::getenv("CUSTOM_DOG_TUNING_CACHE");
      const bool tuning = config.use_sim_time && reuse && std::string(reuse) == "1";
      interface = std::make_unique<ModelCachedLeggedInterface>(
          config.task_file, config.urdf_file, config.reference_file, config.use_friction_cone_cost, tuning);
      interface->SetupModel(config, tuning);
      std::cerr << "[custom_dog_control] CppAD models ready (loaded or compiled) in "
                << std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - model_prepare_start).count()
                << " s; validating the model and configuring NMPC/WBC." << std::endl;
      const auto validation = ModelValidator::Validate(
          interface->getPinocchioInterface(),
          interface->getCentroidalModelInfo());
      if (!validation.ok) {
        last_error = validation.Summary();
        return validation;
      }
      model_joint_slots = validation.model_joint_slots;
      stop_landing_reference = std::make_unique<StopLandingReference>(
          interface->getPinocchioInterface(), model_joint_slots,
          interface->getSwitchedModelReferenceManagerPtr()->getSwingTrajectoryPlanner()->softLandingEnabled(),
          config.rear_touchdown_backshift_m);
      if (!std::isfinite(config.nmpc_touchdown_weight) || config.nmpc_touchdown_weight < 0.)
        throw std::invalid_argument("nmpc_touchdown_weight must be nonnegative and finite");
      solve_touchdown.reset();
      if (config.raibert_foot_placement) {
        if (!config.smooth_swing_xy)
          throw std::invalid_argument("raibert_foot_placement requires smooth_swing_xy");
        stop_landing_reference->ConfigureRaibert(config.nominal_joint_positions,
            .5 * config.trot_period_s + config.trot_double_support_s);
        if (config.nmpc_touchdown_weight > 0.) {
          pending_touchdown = stop_landing_reference->HeadingTargets(Eigen::Vector2d::Zero(), 0., {});
          solve_touchdown = std::make_shared<TouchdownTargets>(pending_touchdown);
          interface->addTouchdownCost(solve_touchdown, config.nmpc_touchdown_weight);
        }
      } else if (config.park_in_place) {
        stop_landing_reference->ConfigureNominalFeet(config.nominal_joint_positions);
      }
      stop_support_model = std::make_unique<ocs2::PinocchioInterface>(
          interface->getPinocchioInterface());

      const auto& info = interface->getCentroidalModelInfo();
      ocs2::CentroidalModelPinocchioMapping mapping(info);
      end_effector_kinematics =
          std::make_unique<ocs2::PinocchioEndEffectorKinematics>(
              interface->getPinocchioInterface(), mapping,
              std::vector<std::string>{
                  std::string(kFootFrameNames[0]), std::string(kFootFrameNames[1]),
                  std::string(kFootFrameNames[2]), std::string(kFootFrameNames[3])});
      wbc = std::make_unique<legged::WeightedWbc>(
          interface->getPinocchioInterface(), info, *end_effector_kinematics);
      wbc->loadTasksSetting(config.task_file, false);
      wbc->setUseJointAccelerationDecision(config.use_joint_acceleration_decision);
      wbc->setContactNormalForceWeight(config.contact_normal_force_weight);
      wbc->setNominalHeightFeedback(
          config.nominal_height_m, config.max_nominal_height_correction_mps2);
      replay_writer.reset();
      replay_sequence = 0;
      const char* replay_setting = std::getenv("CUSTOM_DOG_WBC_REPLAY");
      if (replay_setting && std::string(replay_setting) == "1") {
        if (handoff_enabled) {
          throw std::invalid_argument("WBC replay v3 cannot represent handoff objectives; use cycle traces");
        }
        replay_writer = diagnostics::CycleTrace<diagnostics::WbcReplayRecord>::CreateFromEnvironment(
            "wbc_replay.bin", 3);
      }
#ifdef CUSTOM_DOG_TIMING_PROBE
      wbc->setSolverReuseEnabled(timing_probe::backend_options.wbc_reuse);
      if (timing_probe::backend_options.wbc_compare) {
        wbc_reference = std::make_unique<legged::WeightedWbc>(
            interface->getPinocchioInterface(), info, *end_effector_kinematics);
        wbc_reference->loadTasksSetting(config.task_file, false);
        wbc_reference->setUseJointAccelerationDecision(config.use_joint_acceleration_decision);
        wbc_reference->setContactNormalForceWeight(config.contact_normal_force_weight);
        wbc_reference->setNominalHeightFeedback(config.nominal_height_m, config.max_nominal_height_correction_mps2);
      }
#endif

      auto sqp_settings = interface->sqpSettings();
      if (config.solver_threads > 0) sqp_settings.nThreads = config.solver_threads;
      const auto create_mpc = [&] {
        return std::make_unique<ocs2::SqpMpc>(
            interface->mpcSettings(), sqp_settings,
            interface->getOptimalControlProblem(), interface->getInitializer());
      };
      if (scheduling::IoFirst() && !config.use_sim_time) {
        // OCS2 creates its pool inside SqpMpc. Zero disables its FIFO override.
        // Use a short-lived parent so the pool inherits the solver mask and
        // policy without changing the lifecycle caller, even on exceptions.
        sqp_settings.threadPriority = 0;
        mpc = std::async(std::launch::async, [&] {
          scheduling::ConfigureSolverThread("qr-sqp");
          return create_mpc();
        }).get();
        std::cerr << "[control RT] IO-first: controller FIFO 50, IO FIFO 45, NMPC SCHED_OTHER"
                  << " (requested, shared CPU affinity)\n";
      } else {
        mpc = create_mpc();
      }
      mpc->getSolverPtr()->setReferenceManager(
          interface->getReferenceManagerPtr());
      gait_module = std::make_shared<GaitCommandModule>(
          interface->getSwitchedModelReferenceManagerPtr(),
          config.trot_period_s, config.trot_double_support_s);
      mpc->getSolverPtr()->addSynchronizedModule(gait_module);

      mrt = std::make_unique<ocs2::MPC_MRT_Interface>(*mpc);
      mrt->addMrtObserver(gait_module);
      mrt->initRollout(&interface->getRollout());
      rbd_conversions = std::make_unique<ocs2::CentroidalModelRbdConversions>(
          interface->getPinocchioInterface(), info);

      observation.state = interface->getInitialState();
      observation.input = ocs2::vector_t::Zero(info.inputDim);
      observation.mode = kStanceMode;
      observation.time = 0.0;
      target_position_world = observation.state.segment<2>(6);
      target_heading_yaw = observation.state(9);
      target_heading_update_time = observation.time;
      target_reference_initialized = true;
      pending_target.reset();
      mrt->setCurrentObservation(observation);
      mrt->resetMpcNode(TargetFromCommand(VelocityCommand{}));
      configured_flag = true;
      InvalidateObservation();
      solver_healthy.store(true, std::memory_order_release);
      last_policy_steady_seconds.store(-1.0, std::memory_order_release);
      last_error.clear();
      return validation;
    } catch (const std::exception& exception) {
      configured_flag = false;
      solver_healthy.store(false, std::memory_order_release);
      last_error = exception.what();
      ModelValidationResult result;
      result.errors.push_back(last_error);
      return result;
    }
  }

  void Start() {
    if (!configured_flag || running.exchange(true)) {
      return;
    }
    solver_healthy.store(true, std::memory_order_release);
    last_policy_steady_seconds.store(-1.0, std::memory_order_release);
    {
      std::lock_guard<std::mutex> lock(error_mutex);
      last_error.clear();
    }
    worker = std::thread([this] {
      const bool io_first = scheduling::IoFirst() && !config.use_sim_time;
      if (io_first) {
        scheduling::ConfigureSolverThread("qr-nmpc");
      }
#ifdef CUSTOM_DOG_TIMING_PROBE
      try {
        prctl(PR_SET_NAME, "dog-timing-mpc", 0, 0, 0);
        if (timing_probe::split_nmpc_cpus) timing_probe::ApplyCpuSet(timing_probe::nmpc_cpu_mask);
      } catch (const std::exception& exception) {
        {
          std::lock_guard<std::mutex> lock(error_mutex);
          last_error = std::string("timing probe NMPC affinity: ") + exception.what();
        }
        solver_healthy.store(false, std::memory_order_release);
        running.store(false, std::memory_order_release);
        return;
      }
#endif
      const auto period = std::chrono::duration<double>(
          1.0 / std::max(1.0, config.frequency_hz));
      const auto wall_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
      auto next = std::chrono::steady_clock::now();
      std::optional<std::uint64_t> failed_epoch;
      std::optional<std::uint64_t> pacing_epoch;
      double next_sim_solve = -1.0;
      while (running.load(std::memory_order_acquire)) {
        if (config.use_sim_time) next = std::chrono::steady_clock::now();
        next += wall_period;
        if (config.use_sim_time) {
          std::unique_lock<std::mutex> lock(worker_mutex);
          const bool ready = worker_cv.wait_for(lock, std::chrono::milliseconds(20),
              [this, &pacing_epoch, &next_sim_solve] {
            return !running.load() ||
                (observation_ready.load(std::memory_order_acquire) &&
                 (!pacing_epoch || *pacing_epoch != requested_epoch.load(std::memory_order_acquire) ||
                  latest_observation_time.load(std::memory_order_acquire) + 1e-9 >= next_sim_solve));
          });
          if (!running.load()) break;
          if (!ready) continue;
        }
        if (!observation_ready.load(std::memory_order_acquire)) {
          std::unique_lock<std::mutex> lock(worker_mutex);
          worker_cv.wait_until(lock, next, [this] { return !running.load(); });
          continue;
        }
        const auto start = std::chrono::steady_clock::now();
        std::uint64_t epoch = 0;
        try {
          std::optional<ocs2::TargetTrajectories> target;
          {
            std::lock_guard<std::mutex> lock(target_mutex);
            // Capture the epoch together with its target. Otherwise a reset
            // can make an old solve consume the new epoch's only first target.
            epoch = requested_epoch.load(std::memory_order_acquire);
            // No SQP workers are reading the snapshot between advanceMpc calls.
            if (solve_touchdown) *solve_touchdown = pending_touchdown;
            if (pending_target && (!failed_epoch || *failed_epoch != epoch)) {
              target.emplace(std::move(*pending_target));
              pending_target.reset();
            }
          }
          if (failed_epoch && *failed_epoch == epoch) {
            std::unique_lock<std::mutex> lock(worker_mutex);
            worker_cv.wait_until(lock, next, [this] { return !running.load(); });
            continue;
          }
          if (epoch != completed_epoch.load(std::memory_order_acquire)) {
            if (!target) {
              std::unique_lock<std::mutex> lock(worker_mutex);
              worker_cv.wait_until(lock, next, [this] { return !running.load(); });
              continue;
            }
            // resetMpcNode resets SQP only, leaving MRT evaluation buffers
            // untouched. The epoch barrier prevents consuming those buffers.
            mrt->resetMpcNode(*target);
            gait_module->Request(GaitRequest::Stance, true);
          } else if (target) {
            // ReferenceManager 只在求解线程更新，避免与 advanceMpc 并发修改。
            // 交换区只保留最新目标，控制循环无需等待每个旧目标被求解。
            mrt->getReferenceManager().setTargetTrajectories(
                std::move(*target));
          }
          const double solve_observation_time =
              latest_observation_time.load(std::memory_order_acquire);
          gait_module->BeginSolve();
          mrt->advanceMpc();
          if (config.use_sim_time) {
            // Keep the nominal phase for 250 Hz / 20 Hz fractional periods,
            // but never replay several missed solve deadlines in a burst.
            if (!pacing_epoch || *pacing_epoch != epoch ||
                solve_observation_time >= next_sim_solve + period.count()) {
              next_sim_solve = solve_observation_time + period.count();
            } else {
              next_sim_solve += period.count();
            }
            pacing_epoch = epoch;
          }
          const auto elapsed = std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - start).count();
          last_solve_time_ms.store(elapsed, std::memory_order_release);
          completed_epoch.store(epoch, std::memory_order_release);
          solver_healthy.store(true, std::memory_order_release);
          failed_epoch.reset();
        } catch (const std::exception& exception) {
          {
            std::lock_guard<std::mutex> lock(error_mutex);
            last_error = exception.what();
          }
          solver_healthy.store(false, std::memory_order_release);
          // Latch this epoch instead of destroying the worker. A new explicit
          // calibration/reset epoch retries through resetMpcNode; no RT join.
          failed_epoch = epoch;
          std::cerr << "[custom_dog_control NMPC] solver paused until reset: "
                    << exception.what() << std::endl;
        }
        if (!config.use_sim_time) {
          const auto finish = std::chrono::steady_clock::now();
          next = io_first && !failed_epoch
                     ? scheduling::BoundedSolverDeadline(next, start, finish, wall_period)
                     : std::max(next, finish);
          std::unique_lock<std::mutex> lock(worker_mutex);
          worker_cv.wait_until(lock, next, [this] { return !running.load(); });
        }
      }
    });
  }

  void Stop() {
    running.store(false, std::memory_order_release);
    worker_cv.notify_all();
    if (worker.joinable()) {
      worker.join();
    }
  }

  void InvalidateObservation() {
    contact_force_ramp.Reset();
    ResetWbcReferenceHistory();
    std::lock_guard<std::mutex> lock(target_mutex);
    observation_ready.store(false, std::memory_order_release);
    latest_observation_time.store(-1.0, std::memory_order_release);
    requested_epoch.fetch_add(1, std::memory_order_acq_rel);
    active_policy_seconds = -1.0;
    last_policy_steady_seconds.store(-1.0, std::memory_order_release);
    has_yaw = false;
    target_reference_initialized = false;
    yaw_command_was_active = false;
    swing_command = {};
    target_cross_track_error_m = 0.0;
    pending_target.reset();
  }

  ocs2::TargetTrajectories TargetFromCommand(const VelocityCommand& command) {
    // 生成两个带时间戳的参考点；这是参考预瞄长度，不修改 MPC 求解时域。
    // 静止时维持锚定的 xy/yaw，运动时由 SetVelocityCommand 更新参考锚点。
    const double horizon = std::max(0.2, config.target_horizon_s);
    ocs2::vector_t current_pose = observation.state.segment<6>(6);
    if (target_reference_initialized) {
      current_pose.head<2>() = target_position_world;
      current_pose(3) = target_heading_yaw;
    }
    current_pose(2) = config.nominal_height_m;
    current_pose(4) = 0.0;
    current_pose(5) = 0.0;
    const double yaw = current_pose(3);
    const Eigen::Matrix2d rotation =
        (Eigen::Matrix2d() << std::cos(yaw), -std::sin(yaw),
                              std::sin(yaw), std::cos(yaw)).finished();
    const Eigen::Vector2d velocity_world =
        rotation * Eigen::Vector2d(command.vx, command.vy);

    ocs2::vector_t target_pose = current_pose;
    target_pose(0) += velocity_world.x() * horizon;
    target_pose(1) += velocity_world.y() * horizon;
    target_pose(2) = config.nominal_height_m;
    target_pose(3) = target_heading_yaw + command.yaw * horizon;
    target_pose(4) = 0.0;
    target_pose(5) = 0.0;

    const auto& info = interface->getCentroidalModelInfo();
    auto centroidal_state = [&](const ocs2::vector_t& pose) {
      // 与上游目标发布器一致，直接指定归一化线动量、令角动量参考为零。
      // 若从虚构的基座速度反算，会因本机基座与质心偏置引入额外动量。
      ocs2::vector_t state = ocs2::vector_t::Zero(info.stateDim);
      state.head<3>() =
          Eigen::Vector3d(velocity_world.x(), velocity_world.y(), 0.0);
      state.segment<6>(6) = pose;
      for (std::size_t i = 0; i < kJointCount; ++i) {
        state(12 + model_joint_slots[i]) = config.nominal_joint_positions[i];
      }
      return state;
    };
    ocs2::vector_array_t states{
        centroidal_state(current_pose), centroidal_state(target_pose)};
    ocs2::vector_array_t inputs(
        2, ocs2::vector_t::Zero(observation.input.size()));
    return {
        {observation.time, observation.time + horizon},
        std::move(states), std::move(inputs)};
  }

  ocs2::vector_t UpdateObservation(
      const EstimatedState& estimate,
      const JointSample& joints,
      double observation_time,
      std::size_t planned_mode) {
    const auto& info = interface->getCentroidalModelInfo();
    ocs2::vector_t measured =
        ocs2::vector_t::Zero(2 * info.generalizedCoordinatesNum);
    measured.head<3>() = estimate.euler_zyx;
    measured.segment<3>(3) = estimate.position;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      measured(6 + model_joint_slots[i]) = joints.position[i];
    }
    measured.segment<3>(info.generalizedCoordinatesNum) =
        estimate.angular_velocity_world;
    measured.segment<3>(info.generalizedCoordinatesNum + 3) =
        estimate.velocity_world;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      measured(info.generalizedCoordinatesNum + 6 + model_joint_slots[i]) =
          joints.velocity[i];
    }

    if (solve_touchdown) {
      heading_speed = Eigen::Rotation2Dd(-estimate.euler_zyx(0)) * estimate.velocity_world.head<2>();
      yaw_rate = estimate.angular_velocity_world.z();
      // The command may be held for 50 ms or during braking. Refresh the
      // measured lead without blocking the motor loop or moving the pose anchor.
      std::unique_lock<std::mutex> lock(target_mutex, std::try_to_lock);
      if (lock.owns_lock())
        pending_touchdown = stop_landing_reference->HeadingTargets(heading_speed, yaw_rate, swing_command);
    }
    observation.time = observation_time;
    observation.state =
        rbd_conversions->computeCentroidalStateFromRbdModel(measured);
    if (has_yaw) {
      // 跨越 +/-pi 时选取离上一帧最近的等价角度，保持优化器参考连续。
      const double raw_yaw = observation.state(9);
      observation.state(9) =
          previous_yaw + std::remainder(raw_yaw - previous_yaw, kTwoPi);
    }
    previous_yaw = observation.state(9);
    has_yaw = true;
    observation.mode = planned_mode;
    mrt->setCurrentObservation(observation);
    latest_observation_time.store(observation.time, std::memory_order_release);
    observation_ready.store(true, std::memory_order_release);
    if (config.use_sim_time) worker_cv.notify_one();
    return measured;
  }

  void SetVelocityCommand(
      const VelocityCommand& command, bool reanchor_position,
      bool reanchor_heading) {
    if (!configured_flag) {
      return;
    }
    const bool moving =
        std::max({std::abs(command.vx), std::abs(command.vy),
                  std::abs(command.yaw)}) > 1e-3;
    const bool yaw_command_active = std::abs(command.yaw) > 1e-3;
    if (!target_reference_initialized) {
      target_position_world = observation.state.segment<2>(6);
      target_heading_yaw = observation.state(9);
      target_reference_initialized = true;
    }
    if (reanchor_position) {
      target_position_world = observation.state.segment<2>(6);
    }
    if (reanchor_heading) {
      target_heading_yaw = observation.state(9);
    }
    if (yaw_command_active || yaw_command_was_active) {
      // 转向参考相对最新航向生成；松开转向的第一帧捕获实际航向，随后保持。
      target_heading_yaw = observation.state(9);
    }
    target_cross_track_error_m = 0.0;
    if (moving) {
      if (!reanchor_position && config.max_cross_track_error_m > 0.0 &&
          std::hypot(command.vx, command.vy) > 1e-3) {
        // Use the same heading as TargetFromCommand. Keep only bounded
        // perpendicular position memory; along-command targets never integrate.
        const double c = std::cos(target_heading_yaw);
        const double s = std::sin(target_heading_yaw);
        const std::array<double, 2> observed{
            observation.state(6), observation.state(7)};
        const auto anchor = BoundedCrossTrackAnchor(
            {target_position_world.x(), target_position_world.y()}, observed,
            {c * command.vx - s * command.vy,
             s * command.vx + c * command.vy},
            config.max_cross_track_error_m);
        if (!anchor) {
          {
            std::lock_guard<std::mutex> lock(error_mutex);
            last_error = "invalid bounded cross-track reference";
          }
          solver_healthy.store(false, std::memory_order_release);
          return;
        }
        target_position_world << (*anchor)[0], (*anchor)[1];
        target_cross_track_error_m = std::hypot(
            observed[0] - (*anchor)[0], observed[1] - (*anchor)[1]);
      } else {
        // Disabled, explicit reanchor and pure yaw preserve the original
        // full-XY moving reference. No unbounded along-track target integral.
        target_position_world = observation.state.segment<2>(6);
      }
    }
    // A caller entering a stop requests reanchor_position to capture actual
    // XY. With no such request, stationary updates retain the existing anchor.
    yaw_command_was_active = yaw_command_active;
    swing_command = command;
    target_heading_update_time = observation.time;
    auto target = TargetFromCommand(command);
    {
      std::lock_guard<std::mutex> lock(target_mutex);
      pending_target = std::move(target);
      if (solve_touchdown)
        pending_touchdown = stop_landing_reference->HeadingTargets(heading_speed, yaw_rate, command);
    }
  }

  bool EvaluatePolicy(double now_seconds, PolicySample& output) {
    if (!configured_flag || !observation_ready.load(std::memory_order_acquire) ||
        completed_epoch.load(std::memory_order_acquire) !=
            requested_epoch.load(std::memory_order_acquire) ||
        !mrt->initialPolicyReceived() ||
        !solver_healthy.load(std::memory_order_acquire)) {
      return false;
    }
    try {
      // Trace the old and replacement nominal policy at the identical query
      // time. This observes resets without evaluating an extra controller or
      // modifying the accepted q/dq, and allocates no Eigen temporaries.
      std::array<double, kJointCount> previous_q{}, previous_dq{};
      bool previous_valid = false;
      if (config.cycle_trace_enabled && active_policy_seconds >= 0.0) {
        previous_valid = SampleTraceNominal(previous_q, previous_dq, nullptr);
      }
      if (mrt->updatePolicy()) {
        // 只有新策略被控制线程接收时才更新时间和序号；重复评估旧策略
        // 不能使其重新变“新鲜”，否则后台停滞会被高频评估掩盖。
        active_policy_seconds = now_seconds;
        last_policy_steady_seconds.store(
            SteadyNowSeconds(), std::memory_order_release);
        ++policy_sequence;
      }
      if (active_policy_seconds < 0.0) {
        return false;
      }
      ocs2::vector_t state;
      ocs2::vector_t input;
      std::size_t mode = kStanceMode;
      const double evaluation_time = observation.time;
      mrt->evaluatePolicy(
          evaluation_time, observation.state, state, input, mode);
      if (state.size() != kCentroidalStateDim ||
          input.size() != kCentroidalInputDim ||
          !state.allFinite() || !input.allFinite()) {
        return false;
      }
      if (mode == kStanceMode) {
        // Preserve the existing stance force/feedforward behavior. Trot keeps
        // the contact-force feedback action computed from observation.state.
        ocs2::vector_t feedforward_state;
        ocs2::vector_t feedforward_input;
        std::size_t feedforward_mode = mode;
        mrt->evaluatePolicy(
            evaluation_time, state, feedforward_state,
            feedforward_input, feedforward_mode);
        if (feedforward_mode == mode && feedforward_input.size() == kCentroidalInputDim &&
            feedforward_input.allFinite()) {
          input = std::move(feedforward_input);
        }
      }
      if (config.nominal_joint_reference) {
        // One active policy/time/side for both nominal q and nominal input dq.
        // No updatePolicy() occurs between evaluatePolicy and this snapshot.
        const auto nominal = SampleNominalJointReference(
            mrt->getPolicy(), evaluation_time, mode);
        if (!nominal) return false;
        for (std::size_t slot = 0; slot < kJointCount; ++slot) {
          state(12 + slot) = nominal->position_model_rad[slot];
          input(12 + slot) = nominal->velocity_model_rad_s[slot];
        }
      }
      for (std::size_t i = 0; i < kCentroidalStateDim; ++i) {
        output.state[i] = state(i);
      }
      for (std::size_t i = 0; i < kCentroidalInputDim; ++i) {
        output.input[i] = input(i);
      }
      // MRT policy evaluation includes feedback. Read the corresponding
      // nominal forces from the same active primal and observation time.
      output.nominal_contact_forces_valid = false;
      output.next_contact_mode = kStanceMode;
      output.time_to_contact_change_s = std::numeric_limits<double>::infinity();
      {
        const auto& primal = mrt->getPolicy();
        const auto& times = primal.timeTrajectory_;
        const auto& inputs = primal.inputTrajectory_;
        if (!times.empty() && times.size() == inputs.size()) {
          const auto [left, alpha] = ocs2::LinearInterpolation::timeSegment(evaluation_time, times);
          const auto right = times.size() == 1 ? left : left + 1;
          if (inputs[left].size() == kCentroidalInputDim &&
              inputs[right].size() == kCentroidalInputDim) {
            for (std::size_t i = 0; i < output.nominal_contact_forces.size(); ++i) {
              output.nominal_contact_forces[i] =
                  alpha * inputs[left](i) + (1.0 - alpha) * inputs[right](i);
            }
            output.nominal_contact_forces_valid = std::all_of(
                output.nominal_contact_forces.begin(), output.nominal_contact_forces.end(),
                [](double force) { return std::isfinite(force); });
          }
        }
        const auto& schedule = primal.modeSchedule_;
        output.touchdown_time_s = 0.;
        // Use the same schedule event for the landing pose and the stop
        // descent clock. A diagonal has an end even in a 50% duty gait.
        if ((IsTrotMode(mode) || (config.trot_double_support_s > 0.0 && mode == kStanceMode)) &&
            schedule.modeSequence.size() == schedule.eventTimes.size() + 1) {
          const auto event = std::lower_bound(schedule.eventTimes.begin(), schedule.eventTimes.end(),
                                              evaluation_time);
          const auto index = std::distance(schedule.eventTimes.begin(), event);
          if (event != schedule.eventTimes.end() && schedule.modeSequence[index] == mode) {
            output.next_contact_mode = schedule.modeSequence[index + 1];
            output.time_to_contact_change_s = *event - evaluation_time;
            if ((config.smooth_swing_xy || config.park_in_place) && IsTrotMode(mode) && times.size() >= 2 &&
                primal.stateTrajectory_.size() == times.size() &&
                (output.next_contact_mode | mode) == kStanceMode &&
                *event >= times.front() && *event <= times.back()) {
              const auto [left, alpha] = ocs2::LinearInterpolation::timeSegment(*event, times);
              const auto& a = primal.stateTrajectory_[left];
              const auto& b = primal.stateTrajectory_[left + 1];
              if (a.size() == kCentroidalStateDim && b.size() == kCentroidalStateDim &&
                  a.allFinite() && b.allFinite()) {
                output.touchdown_time_s = *event;
                for (std::size_t k = 0; k < output.touchdown_q.size(); ++k)
                  output.touchdown_q[k] = alpha * a(6 + k) + (1. - alpha) * b(6 + k);
              }
            }
          }
        }
      }
      output.sequence = policy_sequence;
      output.mode = mode;
      output.observation_time = observation.time;
      output.generated_at_seconds = active_policy_seconds;
      output.solve_time_ms = last_solve_time_ms.load(std::memory_order_acquire);
      output.valid = true;
      if (config.cycle_trace_enabled) {
        reference_trace.flags = 0;
        reference_trace.query_time_s = evaluation_time;
        reference_trace.previous_nominal_position = previous_q;
        reference_trace.previous_nominal_velocity = previous_dq;
        if (previous_valid) reference_trace.flags |= 1024;
        if (SampleTraceNominal(reference_trace.nominal_position,
                               reference_trace.nominal_velocity, &reference_trace)) {
          reference_trace.flags |= 512;
        }
        for (std::size_t i = 0; i < kJointCount; ++i) {
          const auto slot = model_joint_slots[i];
          reference_trace.policy_position[i] = state(12 + slot);
          reference_trace.policy_velocity[i] = input(12 + slot);
        }
      }
      return true;
    } catch (const std::exception& exception) {
      {
        std::lock_guard<std::mutex> lock(error_mutex);
        last_error = exception.what();
      }
      solver_healthy.store(false, std::memory_order_release);
      std::cerr << "[custom_dog_control NMPC] policy evaluation failed: "
                << exception.what() << std::endl;
      return false;
    }
  }

  bool SampleTraceNominal(std::array<double, kJointCount>& q,
                          std::array<double, kJointCount>& dq,
                          diagnostics::ControllerCycleRecord* trace) const noexcept {
    try {
      const bool valid = diagnostics::SampleCycleTraceNominal(
          mrt->getPolicy(), observation.time, model_joint_slots, q, dq, trace);
      if (valid && trace) {
        trace->source_observation_s = mrt->getCommand().mpcInitObservation_.time;
      }
      return valid;
    } catch (...) { return false; }  // Trace failures never reject a policy.
  }

  void ResetWbcReferenceHistory() {
    diagonal_transition.Reset();
    rear_touchdown_handoff.Reset();
    velocity_reference_limiter.Reset();
    for (auto& brake : swing_calf_brakes) brake.Reset();
    previous_wbc_reference_valid = false;
    stop_force_active = false;
    stop_balancing_forces = false;
    stop_tripod_balancing_eligible = false;
    stop_tripod_mode = 0;
    stop_tripod_dwell_s = 0.0;
    blend_planted_reference = false;
    if (stop_landing_reference) {
      stop_landing_reference->Reset();
      stop_landing_reference->ResetSwing();
      stop_landing_reference->ResetLift();
    }
    if (wbc) wbc->resetInputHistory();
#ifdef CUSTOM_DOG_TIMING_PROBE
    if (wbc_reference) wbc_reference->resetInputHistory();
#endif
  }

  struct TripodForceTarget {
    ContactForces force;
    bool support_feet_quiet;
    std::size_t trusted_mode;
  };

  std::optional<TripodForceTarget> StopTripodForceTarget(
      const StanceContactTransferOutput& contact, const ocs2::vector_t& measured,
      const std::array<double, kLegCount>& force_bounds, double weight_n,
      const ContactForces& regular_target) {
    std::array<bool, kLegCount> trusted{};
    std::size_t incoming = 0;
    std::size_t trusted_mode = 0;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      trusted[leg] = contact.load_fraction[leg] == 1.0;
      if (trusted[leg]) trusted_mode |= (8U >> leg);
      else incoming = leg;
    }
    if (std::count(trusted.begin(), trusted.end(), true) != 3) return std::nullopt;

    constexpr int coordinates = 6 + kJointCount;
    if (measured.segment<2>(1).cwiseAbs().maxCoeff() > 0.25 ||
        measured.segment<3>(coordinates).norm() > 0.35 ||
        measured.segment<3>(coordinates + 3).norm() > 0.08) {
      return std::nullopt;
    }

    // Use the encoder/IMU pose and the actual inertial COM, independently
    // from the estimator's planned-contact-constrained foot positions.
    const auto& model = stop_support_model->getModel();
    auto& data = stop_support_model->getData();
    Eigen::Matrix<double, coordinates, 1> q, v;
    q.head<3>().setZero();
    q.segment<3>(3) = measured.head<3>();
    q.tail<kJointCount>() = measured.segment<kJointCount>(6);
    v.head<3>() = measured.segment<3>(coordinates + 3);
    v.segment<3>(3) = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(
        q.segment<3>(3), measured.segment<3>(coordinates));
    v.tail<kJointCount>() = measured.segment<kJointCount>(coordinates + 6);
    const Eigen::Vector3d com = pinocchio::centerOfMass(model, data, q, v, false);
    pinocchio::updateFramePlacements(model, data);
    const auto& frame_indices = interface->getCentroidalModelInfo().endEffectorFrameIndices;
    StanceFeet feet{};
    bool support_feet_quiet = true;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
      const auto& point = data.oMf[frame_indices[leg]].translation();
      feet[leg] = {point.x(), point.y(), point.z()};
      if (!trusted[leg]) continue;
      const auto speed = pinocchio::getFrameVelocity(
          model, data, frame_indices[leg], pinocchio::LOCAL_WORLD_ALIGNED).linear().norm();
      if (!std::isfinite(speed) || speed > 0.32) return std::nullopt;
      support_feet_quiet &= speed <= 0.16;
    }

    const double probe_force_n = std::min(weight_n * contact.probe_fraction[incoming],
                                          force_bounds[incoming]);
    auto target = BalanceStanceTripod(
        feet, trusted, force_bounds, {com.x(), com.y()}, weight_n, probe_force_n);
    if (!target) return std::nullopt;
    const double fourth_load = contact.load_fraction[incoming];
    for (std::size_t i = 0; i < target->size(); ++i) {
      (*target)[i] = (1.0 - fourth_load) * (*target)[i] + fourth_load * regular_target[i];
    }
    return TripodForceTarget{*target, support_feet_quiet, trusted_mode};
  }

  WbcOutput ComputeWbc(
      const PolicySample& policy,
      const ocs2::vector_t& measured_rbd_state,
      double period_seconds,
      bool stable_stance,
      const StanceContactTransferOutput& stop_contact,
      std::optional<StanceHeightReference> recovery, double stance_forward_correction_mps2) {
#ifdef CUSTOM_DOG_TIMING_PROBE
    // Each attempted call owns its diagnostics, including rejection before
    // update(). A failed call must never borrow the preceding cycle's metrics.
    timing_probe::last_wbc_probe = {};
    timing_probe::last_wbc_probe.measured.failed = true;
#endif
    WbcOutput output;
    const auto reject = [this, &output]() {
      output.valid = false;
      ResetWbcReferenceHistory();
      return output;
    };
    try {
      if (!configured_flag || !interface || !wbc || !policy.valid ||
          measured_rbd_state.size() != static_cast<Eigen::Index>(2 * (6 + kJointCount)) ||
          !measured_rbd_state.allFinite() || !std::isfinite(policy.observation_time) ||
          !std::isfinite(period_seconds) || period_seconds <= 0.0 || period_seconds > 0.1) {
        return reject();
      }
      ocs2::vector_t desired_state(kCentroidalStateDim);
      ocs2::vector_t desired_input(kCentroidalInputDim);
      for (std::size_t i = 0; i < kCentroidalStateDim; ++i) {
        desired_state(i) = policy.state[i];
      }
      for (std::size_t i = 0; i < kCentroidalInputDim; ++i) {
        desired_input(i) = policy.input[i];
      }
      if (!desired_state.allFinite() || !desired_input.allFinite()) {
        return reject();
      }
      const auto wbc_mode = stop_contact.active ? stop_contact.wbcContactMode() : policy.mode;
      output.support_mode = wbc_mode;
      if (stop_contact.active && !stop_force_active) {
        if (!previous_wbc_reference_valid) return reject();
        stop_tripod_dwell_s = 0.0;
        stop_tripod_balancing_eligible = false;
        stop_tripod_mode = 0;
        // The last applied reference seeds the first stop update. A transient
        // two-foot QP solution is not a steady load to hold during landing.
        stop_balancing_forces = true;
      }
      stop_force_active = stop_contact.active;
      constexpr std::array<double, kLegCount> hard_contact_motion{{1.0, 1.0, 1.0, 1.0}};
      auto motion_weights = stop_contact.active ? stop_contact.load_fraction : hard_contact_motion;
      if (stop_contact.active) {
        for (std::size_t leg = 0; leg < kLegCount; ++leg) {
          motion_weights[leg] = std::max(motion_weights[leg], stop_contact.probe_fraction[leg]);
        }
      } else if (!stable_stance) {
        stop_balancing_forces = false;
      }
      // 在 WBC 前投影 NMPC 目标到关节安全区间，并收紧髋外展角以避免交叉落足。
      // 位置被截断时同步清零该关节目标速度，避免继续朝越界方向运动。
      auto joint_positions = ocs2::centroidal_model::getJointAngles(
          desired_state, interface->getCentroidalModelInfo());
      auto joint_velocities = ocs2::centroidal_model::getJointVelocities(
          desired_input, interface->getCentroidalModelInfo());
      std::array<bool, kJointCount> projected_joint{};
      std::array<double, kJointCount> position_lower{}, position_upper{};
      const auto& model = interface->getPinocchioInterface().getModel();
      for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto joint_id = model.getJointId(std::string(kJointNames[i]));
        const auto q_index = model.joints[joint_id].idx_q();
        const std::size_t slot = static_cast<std::size_t>(model_joint_slots[i]);
        double lower = model.lowerPositionLimit(q_index) + config.joint_limit_margin_rad;
        double upper = model.upperPositionLimit(q_index) - config.joint_limit_margin_rad;
        if (i % kJointsPerLeg == 0) {
          lower = std::max(lower, -config.max_hip_angle_rad);
          upper = std::min(upper, config.max_hip_angle_rad);
        }
        if (!std::isfinite(lower) || !std::isfinite(upper) || lower > upper) {
          return reject();
        }
        position_lower[i] = lower;
        position_upper[i] = upper;
        const double projected = std::clamp(joint_positions(slot), lower, upper);
        if (projected != joint_positions(slot)) {
          projected_joint[i] = true;
          joint_positions(slot) = projected;
          joint_velocities(slot) = 0.0;
        }
        desired_state(12 + slot) = joint_positions(slot);
        desired_input(12 + slot) = joint_velocities(slot);
      }

      // Shape the common reference before velocity limiting, PD reservation
      // and QP assembly. Never compete with landing or limit projection.
      const bool parking_swing = config.park_in_place && (stop_contact.descent.nominal_step ||
          stop_landing_reference->FinishingParkingSwing(wbc_mode));
      if ((config.smooth_swing_xy || parking_swing || stop_contact.descent.depth_m > 0.) &&
          IsTrotMode(wbc_mode) && !stop_contact.active &&
          std::none_of(projected_joint.begin(), projected_joint.end(), [](bool x) { return x; })) {
        auto reference = rbd_conversions->computeRbdStateFromCentroidalModel(desired_state, desired_input);
        output.shaped_swing_legs = stop_landing_reference->ShapeSwing(
            policy, measured_rbd_state, position_lower, position_upper, reference, stop_contact.descent,
            config.smooth_swing_xy && std::abs(swing_command.vx) >= .10 &&
                std::abs(swing_command.vy) <= .03 && std::abs(swing_command.yaw) <= .12,
            swing_command, config.smooth_swing_xy);
        const bool handoff = (config.raibert_foot_placement || config.rear_touchdown_backshift_m > 0.) &&
            config.smooth_swing_xy &&
            rear_touchdown_handoff.BeginTick(wbc_mode, output.shaped_swing_legs == 2,
                                              period_seconds) && previous_wbc_reference_valid;
        if (handoff) {
          // Both corrected feet need a continuous return to the moving stance policy.
          const auto joints = (config.raibert_foot_placement ? 2 : 1) * kJointsPerLeg;
          for (std::size_t j = 0; j < joints; ++j) {
            const auto rear = rear_touchdown_handoff.leg();
            const auto leg = j < kJointsPerLeg ? rear : kLegCount - 1 - rear;
            const auto i = kJointsPerLeg * leg + j % kJointsPerLeg;
            const auto index = 6 + model_joint_slots[i];
            const auto next = rear_touchdown_handoff.Blend(j, previous_wbc_reference[i],
                {reference(index), reference(18 + index)}, position_lower[i], position_upper[i],
                model.velocityLimit(index));
            reference(index) = next.position;
            reference(18 + index) = next.velocity;
          }
        }
        if (output.shaped_swing_legs || handoff) {
          desired_state = rbd_conversions->computeCentroidalStateFromRbdModel(reference);
          desired_input.tail<kJointCount>() = reference.tail<kJointCount>();
        }
      } else {
        stop_landing_reference->ResetSwing();
        rear_touchdown_handoff.Reset();
      }

      std::array<double, kJointCount> raw_velocity{}, acceleration_limits{};
      acceleration_limits.fill(config.joint_velocity_acceleration_limit);
      for (std::size_t i = 0; i < kJointCount; ++i) {
        raw_velocity[i] = desired_input(12 + model_joint_slots[i]);
        if (projected_joint[i]) acceleration_limits[i] = 0.0;
      }
      std::optional<PlantedStanceReference> planted;
      if (stable_stance && !stop_contact.active && recovery &&
          (recovery->anchor_confirmed_support || recovery->parked_four_support)) {
        planted = stop_landing_reference->AdvanceLift(
            *recovery, measured_rbd_state,
            previous_wbc_reference_valid ? &previous_wbc_reference : nullptr,
            position_lower, position_upper, period_seconds);
        output.lift_status = stop_landing_reference->lift_status;
      } else {
        stop_landing_reference->ResetLift();
      }
      if (policy.mode != kStanceMode || stop_contact.active) blend_planted_reference = false;
      blend_planted_reference |= planted.has_value();
      const bool smooth_stance = !planted && policy.mode == kStanceMode &&
          ((config.stance_reference_smoothing && stable_stance) || blend_planted_reference);
      const bool smooth_old_support = config.stance_reference_smoothing && stop_contact.active;
      const auto old_support = ContactFlags(stop_contact.previous_contact_mode);
      if (!planted && !smooth_stance && !config.nominal_joint_reference) {
        // The compatibility path retains the existing dq-only input shaping.
        // Nominal q/dq bypass it together; safety projection above remains explicit.
        const auto limited_velocity = velocity_reference_limiter.Update(
            raw_velocity, acceleration_limits, period_seconds);
        if (!limited_velocity) return reject();
        for (std::size_t i = 0; i < kJointCount; ++i) {
          desired_input(12 + model_joint_slots[i]) = (*limited_velocity)[i];
          if (!(smooth_old_support && old_support[i / kJointsPerLeg])) {
            output.velocity_reference_limited_joints += (*limited_velocity)[i] != raw_velocity[i];
          }
        }
      }
      if (planted) {
        // Centroidal velocity reconstruction uses the same base pose and
        // bounded joint pair that formed the stationary foot reference.
        desired_state = rbd_conversions->computeCentroidalStateFromRbdModel(planted->rbd);
        for (std::size_t i = 0; i < kJointCount; ++i) {
          const auto slot = model_joint_slots[i];
          desired_input(12 + slot) = planted->joints[i].velocity;
          output.velocity_reference_limited_joints += planted->joints[i].velocity != raw_velocity[i];
        }
        recovery = planted->height;
        output.stance_anchor_active = true;
      }
      output.stance_height_reference = recovery;
      const auto vertical_reference = recovery
          ? std::make_optional(std::make_pair(recovery->position_m, recovery->velocity_mps))
          : std::nullopt;
      const double extra_height_acceleration = recovery ? recovery->extra_acceleration_limit_mps2 : 0.0;
      const bool parked_anchor = planted && recovery && recovery->parked_four_support && planted->support_quiet;
      const bool trial = parked_anchor && recovery->parked_recovery_trial;
      wbc->setStanceHeightReference(vertical_reference, extra_height_acceleration, trial);
      output.stance_forward_correction_mps2 =
          stable_stance && !stop_contact.active && (!planted || (parked_anchor && !planted->footprint_drift)) && wbc_mode == kStanceMode
              ? stance_forward_correction_mps2 : 0.;
      if (parked_anchor && !planted->footprint_drift && wbc_mode == kStanceMode && planted->forward_acceleration > 0.) {
        // Both terms correct retreat. Do not add two position loops.
        output.stance_forward_correction_mps2 =
            std::max(output.stance_forward_correction_mps2, planted->forward_acceleration);
      }
      wbc->setStanceForwardAcceleration(output.stance_forward_correction_mps2);
      output.desired_base_z_m = desired_state(8);
      if (smooth_stance || smooth_old_support) {
        for (std::size_t i = 0; i < kJointCount; ++i) {
          // The original diagonal remains planted during parking. The two
          // incoming legs have their own Cartesian landing trajectory below.
          if (!smooth_stance && !old_support[i / kJointsPerLeg]) continue;
          const auto slot = model_joint_slots[i];
          // Seed the first MPC sample near the current pose. After walking
          // continue the last WBC pair used by the acceleration task.
          const StanceJointReference previous = previous_wbc_reference_valid
              ? previous_wbc_reference[i]
              : StanceJointReference{
                    std::clamp(measured_rbd_state(6 + slot), position_lower[i], position_upper[i]), 0.0};
          const auto next = AdvanceStanceJointReference(previous, desired_state(12 + slot),
              position_lower[i], position_upper[i], period_seconds);
          desired_state(12 + slot) = next.position;
          desired_input(12 + slot) = next.velocity;
          output.velocity_reference_limited_joints += next.velocity != raw_velocity[i];
        }
      }
      const auto landing = stop_landing_reference->Advance(
          stop_contact, measured_rbd_state,
          previous_wbc_reference_valid ? &previous_wbc_reference : nullptr,
          position_lower, position_upper, period_seconds,
          config.joint_velocity_acceleration_limit);
      legged::WbcBase::StopLandingReferences landing_kinematics{};
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        if (!landing[leg]) continue;
        landing_kinematics[leg] = {landing[leg]->world_position, landing[leg]->world_velocity};
        for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
          const auto slot = model_joint_slots[leg * kJointsPerLeg + j];
          desired_state(12 + slot) = landing[leg]->joints[j].position;
          desired_input(12 + slot) = landing[leg]->joints[j].velocity;
        }
      }
      wbc->setStopLandingReferences(landing_kinematics);
      bool braking_swing = false;
      if (config.swing_calf_brake) {
        const auto contact = ContactFlags(wbc_mode);
        for (std::size_t leg = 0; leg < kLegCount; ++leg) {
          const std::size_t i = leg * kJointsPerLeg + 2;
          if (!IsTrotMode(wbc_mode) || contact[leg] || stop_contact.active || projected_joint[i] ||
              !previous_wbc_reference_valid) {
            swing_calf_brakes[leg].Reset();
            continue;
          }
          const int slot = model_joint_slots[i];
          const auto next = swing_calf_brakes[leg].Advance(
              previous_wbc_reference[i], {desired_state(12 + slot), desired_input(12 + slot)},
              measured_rbd_state(6 + slot), measured_rbd_state(24 + slot),
              model.lowerPositionLimit(6 + slot) + wbc->jointPositionMargin(),
              model.upperPositionLimit(6 + slot) - wbc->jointPositionMargin(),
              position_lower[i], position_upper[i], model.velocityLimit(6 + slot),
              config.joint_velocity_acceleration_limit, period_seconds);
          if (next) {
            desired_state(12 + slot) = next->position;
            desired_input(12 + slot) = next->velocity;
            braking_swing = true;
          }
        }
      }
      if ((planted || smooth_stance || smooth_old_support || braking_swing) && !config.nominal_joint_reference) {
        // Keep the gait limiter aligned with both planted and landing commands.
        for (std::size_t i = 0; i < kJointCount; ++i) {
          raw_velocity[i] = desired_input(12 + model_joint_slots[i]);
        }
        velocity_reference_limiter.Reset();
        if (!velocity_reference_limiter.Update(raw_velocity, acceleration_limits, period_seconds)) {
          return reject();
        }
      }
      HybridJointCommand pd_reference;
      JointSample measured_joints;
      std::array<double, kJointCount> effort_limits{};
      for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto slot = model_joint_slots[i];
        pd_reference.position[i] = desired_state(12 + slot);
        pd_reference.velocity[i] = desired_input(12 + slot);
        pd_reference.kp[i] = stop_contact.LandingKp(i, config.motion_joint_kp[i],
            pd_reference.position[i] - measured_rbd_state(6 + slot));
        pd_reference.kd[i] = config.motion_joint_kd;
        measured_joints.position[i] = measured_rbd_state(6 + slot);
        measured_joints.velocity[i] = measured_rbd_state(24 + slot);
        measured_joints.valid[i] = 1.0;
        const auto joint_id = model.getJointId(std::string(kJointNames[i]));
        effort_limits[i] = model.effortLimit(model.joints[joint_id].idx_v());
      }
      ocs2::vector_t feedforward_bounds = ocs2::vector_t::Constant(
          kJointCount, std::numeric_limits<double>::infinity());
      ocs2::vector_t pd_nominal = ocs2::vector_t::Zero(kJointCount);
      ocs2::vector_t pd_lower = pd_nominal, pd_upper = pd_nominal;
      std::array<double, kJointCount> host_sample_pd{};
      output.joint_pd_gain_scale.fill(1.0);
      if (config.host_total_torque_command) {
        // The QP tail is the actual fixed total request: leave EOM PD bias
        // zero and cap that total directly. Save same-sample PD only to expose
        // an internal residual FF after solving, never as a second actuator.
        for (std::size_t i = 0; i < kJointCount; ++i) {
          host_sample_pd[i] = EquivalentEffort(pd_reference, measured_joints, i);
          if (!std::isfinite(host_sample_pd[i])) {
            return reject();
          }
        }
      } else if (config.motor_pd_window_model.horizon_seconds > 0.0) {
        SignedMotorPdBudget pd_budget;
        if (!ComputeSignedMotorPdBudget(pd_reference, measured_joints, effort_limits,
                config.motor_pd_window_model, pd_budget) ||
            !pd_budget.all_feedforward_intervals_feasible) {
          return reject();
        }
        for (std::size_t i = 0; i < kJointCount; ++i) {
          const auto slot = model_joint_slots[i];
          pd_nominal(slot) = pd_budget.pd_nominal_nm[i];
          pd_lower(slot) = pd_budget.pd_min_nm[i];
          pd_upper(slot) = pd_budget.pd_max_nm[i];
          output.pd_window_reservation_nm[i] =
              std::max(std::abs(pd_lower(slot)), std::abs(pd_upper(slot)));
        }
      }
      // Host-total mode keeps this PD model zero: the decision already is the
      // total actuator request. All other tasks still use the same q/dq pair.
      // With inner motor PD and H>0 the
      // decision torque is FF, while rigid-body dynamics sees FF + nominal PD.
      // D>0 uses a constant-velocity execution-PD center and holds the current
      // M/J/contact model: a zeroth-order dynamics approximation, not rollout.
      // The hard inequalities additionally cover the signed PD window, rather
      // than shrinking useful support by an unsigned PD reserve.
      wbc->setMotorPdTorqueModel(pd_nominal, pd_lower, pd_upper);
      wbc->setJointTorqueUpperBounds(feedforward_bounds);

      const auto support = ContactFlags(wbc_mode);
      const double mass_kg = interface->getCentroidalModelInfo().robotMass;
      const double weight_n = mass_kg * 9.81;
      auto force_bounds = contact_force_ramp.Update(
          support, period_seconds, config.contact_force_ramp_s, weight_n);
      if (!stop_contact.active && config.limit_trot_contact_reference &&
          policy.mode == kStanceMode && IsTrotMode(policy.next_contact_mode)) {
        // Keep the swing task available as an incoming contact builds load.
        // A foot with a zero force cap must not also be fixed by hard contact.
        for (std::size_t leg = 0; leg < kLegCount; ++leg) {
          motion_weights[leg] = std::min(1.0, force_bounds[leg] / weight_n);
        }
      }
      wbc->setContactMotionWeights(motion_weights);
      // When the plan includes overlapping support, taper the outgoing feet
      // during the last part of it. Their new diagonal can already carry load.
      const double transfer_s = std::min(config.contact_force_ramp_s, config.trot_double_support_s);
      if (config.limit_trot_contact_reference && transfer_s > 0.0 && policy.mode == kStanceMode &&
          IsTrotMode(policy.next_contact_mode) && policy.time_to_contact_change_s < transfer_s) {
        const auto keeping_support = ContactFlags(policy.next_contact_mode);
        const double unloading_bound = weight_n * std::max(0.0, policy.time_to_contact_change_s) /
            transfer_s;
        for (std::size_t leg = 0; leg < kLegCount; ++leg) {
          if (!keeping_support[leg]) force_bounds[leg] = std::min(force_bounds[leg], unloading_bound);
        }
      }
      bool transferring_load = false;
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        transferring_load |= support[leg] && std::isfinite(force_bounds[leg]);
      }
      const bool overlap = wbc_mode == kStanceMode && IsTrotMode(policy.next_contact_mode)
          && !stop_contact.active && !stop_balancing_forces && !planted && previous_wbc_reference_valid
          && config.limit_trot_contact_reference && config.trot_double_support_s > 0.
          && config.contact_force_ramp_s > 0. && config.max_contact_force_feedback_az_mps2 > 0.;
      Handoff phase = previous_wbc_reference_valid ? previous_phase : Handoff{};
      const bool phase_allowed = handoff_enabled && !stop_contact.active && !stop_balancing_forces &&
          !planted && !config.host_total_torque_command && wbc_mode == policy.mode &&
          config.trot_double_support_s > 0. && config.limit_trot_contact_reference;
      const double preview = phase_allowed ? phase.preview(wbc_mode, policy.next_contact_mode,
          policy.time_to_contact_change_s, config.handoff_preview_s) : 0.;
      const bool handoff = phase_allowed && phase.update(wbc_mode, policy.next_contact_mode, overlap);
      StanceFeet transfer_feet{};
      ContactForces pre_transfer{};
      std::optional<std::size_t> probe_leg;
      // A four-foot phase during trot or initial PD handoff is not a
      // confirmed parking transfer. Do not require an IK lift to be active.
      const bool parked = stable_stance && !stop_contact.active && recovery &&
          recovery->parked_four_support && previous_wbc_reference_valid &&
          wbc_mode == kStanceMode && !transferring_load;
      if (stop_contact.active || stop_balancing_forces || planted || parked ||
          config.use_friction_cone_cost ||
          (config.limit_trot_contact_reference && (IsTrotMode(wbc_mode) || transferring_load))) {
        std::array<double, 3 * kLegCount> evaluated;
        std::copy_n(policy.input.begin(), evaluated.size(), evaluated.begin());
        const auto full_policy = evaluated;
        auto nominal = policy.nominal_contact_forces_valid ? policy.nominal_contact_forces : evaluated;
        if (stop_contact.active) {
          for (std::size_t leg = 0; leg < kLegCount; ++leg) {
            if (motion_weights[leg] < 1.0) {
              force_bounds[leg] = std::min(force_bounds[leg], weight_n * motion_weights[leg]);
            }
            if (stop_contact.load_fraction[leg] == 0.0 && stop_contact.probe_fraction[leg] > 0.0) {
              const double probe = std::min(force_bounds[leg], weight_n * stop_contact.probe_fraction[leg]);
              // Reserve a small normal test load even when the standing
              // policy assigns this foot no force. The whole-body budget
              // remains based on the original four-foot policy below.
              const auto offset = 3 * leg;
              nominal[offset] = nominal[offset + 1] = evaluated[offset] = evaluated[offset + 1] = 0.0;
              nominal[offset + 2] = evaluated[offset + 2] = probe;
              if (probe > 0.0) probe_leg = leg;
            }
          }
        }
        const double max_vertical_correction_n = config.max_contact_force_feedback_az_mps2 > 0.0
            ? mass_kg * config.max_contact_force_feedback_az_mps2
            : std::numeric_limits<double>::infinity();
        const auto feasible = LimitContactForceReference(
            evaluated, nominal, support, force_bounds, wbc->frictionCoefficient(),
            max_vertical_correction_n);
        if (!feasible) return reject();
        auto target = feasible->force;
        pre_transfer = target;
        if (overlap && (config.redistribute_trot_load || replay_writer)) {
          const auto begin = std::chrono::steady_clock::now();
          const auto& model = stop_support_model->getModel();
          auto& data = stop_support_model->getData();
          Eigen::Matrix<double, 18, 1> q;
          q.head<3>().setZero();
          q.segment<3>(3) = measured_rbd_state.head<3>();
          q.tail<12>() = measured_rbd_state.segment<12>(6);
          pinocchio::forwardKinematics(model, data, q);
          pinocchio::updateFramePlacements(model, data);
          const auto& frames = interface->getCentroidalModelInfo().endEffectorFrameIndices;
          for (std::size_t i = 0; i < 4; ++i) {
            const auto& f = data.oMf[frames[i]].translation();
            transfer_feet[i] = {f.x(), f.y(), f.z()};
          }
          if (config.redistribute_trot_load) {
            const auto distributed = RedistributeTrotLoad(target, nominal, last_valid_contact_reference,
                transfer_feet, force_bounds, policy.next_contact_mode, weight_n, max_vertical_correction_n);
            if (!distributed) return reject();
            target = distributed->force;
            output.missing_load_n = distributed->missing_n;
          }
          output.transfer_compute_us = std::chrono::duration<double, std::micro>(
              std::chrono::steady_clock::now()-begin).count();
        }
        if (handoff && overlap) {
          ShapeHandoff(target, force_bounds, policy.next_contact_mode,
                       1. - policy.time_to_contact_change_s / config.trot_double_support_s,
                       config.handoff_curve_blend, wbc->frictionCoefficient());
        }
        bool hold_feasible_force = false;
        if (parked && measured_rbd_state.segment<2>(1).cwiseAbs().maxCoeff() <= .30 &&
            measured_rbd_state.segment<3>(18).norm() <= .35 &&
            measured_rbd_state.segment<3>(21).norm() <= .10) {
          // Use the measured configuration, not the future IK pose. Vertical
          // mg support has zero net shear and balances pitch and roll. The
          // base acceleration task and QP retain authority for corrections.
          const auto& model = stop_support_model->getModel();
          auto& data = stop_support_model->getData();
          Eigen::Matrix<double, 18, 1> q;
          q.head<3>().setZero();
          q.segment<3>(3) = measured_rbd_state.head<3>();
          q.tail<12>() = measured_rbd_state.segment<12>(6);
          const Eigen::Vector3d com = pinocchio::centerOfMass(model, data, q, false);
          pinocchio::updateFramePlacements(model, data);
          const auto& frames = interface->getCentroidalModelInfo().endEffectorFrameIndices;
          StanceFeet feet{};
          for (std::size_t i = 0; i < kLegCount; ++i) {
            const Eigen::Vector3d arm = data.oMf[frames[i]].translation() - com;
            feet[i] = {arm.x(), arm.y(), arm.z()};
          }
          if (const auto balanced = BalanceParkedStance(feet, force_bounds, weight_n, recovery->weak_front_leg)) {
            target = *balanced;
            output.parked_load_balanced = true;
            stop_balancing_forces = true;
          }
        } else if (!parked && planted && planted->support_quiet) {
          if (const auto balanced = BalancePlantedFrontLoad(
                  planted->feet_relative_to_com, target, force_bounds, wbc->frictionCoefficient())) {
            target = *balanced;
            stop_balancing_forces = true;
          }
        }
        if (stop_contact.active) {
          const auto distributed = DistributeStopContactLoad(
              target, full_policy, stop_contact.load_fraction, force_bounds, weight_n, max_vertical_correction_n);
          if (!distributed) return reject();
          target = *distributed;
          if (stop_contact.redistribute && stop_contact.feet_relative_to_com) {
            if (const auto balanced = BalanceStopSupport(*stop_contact.feet_relative_to_com,
                    target, stop_contact.load_fraction, force_bounds, weight_n)) {
              target = *balanced;
              stop_balancing_forces = true;
              output.parked_load_balanced = true;
            }
          } else if (stop_contact.priority_leg && stop_contact.weak_tripod_s >= .040) {
            target = UnloadWeakTripodFoot(target, 3 - *stop_contact.priority_leg, force_bounds, weight_n);
          }
          constexpr double tripod_dwell_s = 0.04;
          const auto tripod = output.parked_load_balanced ? std::nullopt : StopTripodForceTarget(
              stop_contact, measured_rbd_state, force_bounds, weight_n, target);
          // Encoder-derived foot speed can flicker on a quiet stance. Hold
          // the last feasible reference briefly while that evidence drops.
          // Loss of support, geometry, or a quiet base resets it immediately.
          const double step = std::min(period_seconds, 0.004);
          const auto tripod_mode = tripod ? tripod->trusted_mode : 0;
          if (tripod_mode != stop_tripod_mode) {
            stop_tripod_dwell_s = 0.0;
            stop_tripod_balancing_eligible = false;
            stop_tripod_mode = tripod_mode;
          }
          stop_tripod_dwell_s = tripod ? std::clamp(
              stop_tripod_dwell_s + (tripod->support_feet_quiet ? step : -step),
              0.0, tripod_dwell_s) : 0.0;
          stop_tripod_balancing_eligible = stop_tripod_dwell_s >= tripod_dwell_s ||
              (stop_tripod_balancing_eligible && stop_tripod_dwell_s > 0.0);
          if (tripod && stop_tripod_balancing_eligible) {
            hold_feasible_force = !tripod->support_feet_quiet;
            if (!hold_feasible_force) target = tripod->force;
            stop_balancing_forces = true;
          }
        }
        // Keep the slew limit through loss and re-acquisition of quiet
        // support, even after the preceding equilibrium target was reached.
        if (stop_balancing_forces || parked) {
          const auto previous = LimitContactForceReference(
              last_valid_contact_reference, last_valid_contact_reference,
              support, force_bounds, wbc->frictionCoefficient());
          if (!previous) return reject();
          constexpr double force_rate_n_per_s = 250.0;
          const auto slewed = hold_feasible_force ? previous->force : SlewContactForceReference(
              previous->force, target, force_rate_n_per_s * std::min(period_seconds, 0.004));
          stop_balancing_forces = stop_contact.active || slewed != target;
          target = slewed;
        }
        for (std::size_t i = 0; i < target.size(); ++i) desired_input(i) = target[i];
        output.contact_feedback_scale = feasible->feedback_scale;
      }
      const bool quiet_static = stable_stance && !stop_contact.active && !stop_balancing_forces &&
          !planted && wbc_mode == kStanceMode && policy.next_contact_mode == kStanceMode &&
          !transferring_load && !vertical_reference && !config.host_total_torque_command;
      if (config.smooth_static_force && quiet_static && previous_quiet && previous_wbc_reference_valid) {
        if (previous_policy != policy.sequence) smooth_remaining = 0.020;
        if (smooth_remaining > 0.) {
          const double blend = std::min(1., period_seconds/smooth_remaining);
          ContactForces filtered{};
          for (int i=0; i<12; ++i)
            filtered[i] = last_valid_contact_reference[i] + blend*(desired_input(i)-last_valid_contact_reference[i]);
          const auto bounded = LimitContactForceReference(filtered, filtered, support, force_bounds, wbc->frictionCoefficient());
          if (!bounded) return reject();
          std::copy_n(bounded->force.begin(), 12, desired_input.data());
          smooth_remaining = std::max(0., smooth_remaining-period_seconds);
        }
      } else smooth_remaining = 0.;
      previous_policy = policy.sequence;
      previous_quiet = quiet_static;
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        output.desired_fz_n[leg] = desired_input(3 * leg + 2);
      }
      wbc->setContactNormalForceUpperBounds(Eigen::Map<const ocs2::vector_t>(
          force_bounds.data(), force_bounds.size()));
      wbc->setStopProbeLeg(probe_leg);
      const double rate_scale = std::min(1.0, 0.004 / period_seconds);
      const double force_rate = (handoff ? 1. : preview) * config.handoff_force_rate_weight * rate_scale;
      if (handoff_enabled) wbc->setContactForceRate(previous_qp_force, force_rate);
      const bool continuity_enabled = handoff_enabled || config.support_torque_continuity_weight > 0.0 || replay_writer != nullptr;
      std::array<bool, kJointCount> support_joints{};
      bool established_diagonal = false;
      bool has_previous_support = false;
      double continuity_weight = 0.0;
      if (continuity_enabled) {
        established_diagonal = (IsTrotMode(wbc_mode) || (config.smooth_static_force && quiet_static)) && !stop_contact.active && !config.host_total_torque_command;
        for (std::size_t i = 0; i < kJointCount; ++i) {
          const auto leg = i / kJointsPerLeg;
          support_joints[model_joint_slots[i]] = support[leg];
          if (support[leg] && std::isfinite(force_bounds[leg])) established_diagonal = false;
        }
        has_previous_support = established_diagonal && previous_wbc_reference_valid && previous_established_mode == wbc_mode;
        if (has_previous_support) {
          // Never reduce the existing same-diagonal penalty in preview.
          continuity_weight = std::max(config.support_torque_continuity_weight,
                                       preview * config.handoff_torque_weight) * rate_scale;
        } else if (handoff) {
          // Current support only, including the first loaded tick. Never
          // penalize a released leg for departing from its stance torque.
          continuity_weight = config.handoff_torque_weight * rate_scale;
        }
        wbc->setSupportTorqueContinuity(support_joints, previous_model_ff, continuity_weight);
      }
#ifdef CUSTOM_DOG_TIMING_PROBE
      if (wbc_reference) {
        if (handoff_enabled) wbc_reference->setContactForceRate(previous_qp_force, force_rate);
        wbc_reference->setContactMotionWeights(motion_weights);
        wbc_reference->setStopLandingReferences(landing_kinematics);
        wbc_reference->setStanceHeightReference(vertical_reference, extra_height_acceleration, trial);
        wbc_reference->setStanceForwardAcceleration(output.stance_forward_correction_mps2);
        wbc_reference->setMotorPdTorqueModel(pd_nominal, pd_lower, pd_upper);
        wbc_reference->setJointTorqueUpperBounds(feedforward_bounds);
        wbc_reference->setStopProbeLeg(probe_leg);
        if (continuity_enabled) {
          wbc_reference->setSupportTorqueContinuity(support_joints, previous_model_ff, continuity_weight);
        }
        wbc_reference->setContactNormalForceUpperBounds(Eigen::Map<const ocs2::vector_t>(
            force_bounds.data(), force_bounds.size()));
      }
#endif
      const auto start = std::chrono::steady_clock::now();
      const ocs2::vector_t solution = wbc->update(
          desired_state, desired_input, measured_rbd_state,
          wbc_mode, period_seconds);
      output.solve_time_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start).count();
      if (replay_writer) {
        ++replay_sequence;
        {
          diagnostics::WbcReplayRecord record{};
          record.sequence = replay_sequence;
          record.policy_sequence = policy.sequence;
          record.mode = wbc_mode;
          record.flags = (previous_wbc_reference_valid ? 1u : 0u) | (vertical_reference ? 2u : 0u) |
              (config.use_joint_acceleration_decision ? 4u : 0u) | (has_previous_support ? 16u : 0u) |
              (trial ? 128u : 0u);
          record.previous_ff = previous_model_ff;
          record.continuity_weight = continuity_weight;
          record.normal_force_weight = config.contact_normal_force_weight;
          record.time = policy.observation_time;
          record.period = period_seconds;
          record.nominal_height = config.nominal_height_m;
          record.height_limit = config.max_nominal_height_correction_mps2;
          if (vertical_reference) {
            record.reference_height = vertical_reference->first;
            record.reference_vz = vertical_reference->second;
          }
          record.motion_height_limit = extra_height_acceleration;
          std::copy_n(desired_state.data(), record.state.size(), record.state.begin());
          std::copy_n(desired_input.data(), record.input.size(), record.input.begin());
          std::copy_n(measured_rbd_state.data(), record.measured.size(), record.measured.begin());
          if (previous_wbc_reference_valid) {
            for (std::size_t i = 0; i < kJointCount; ++i) {
              record.previous_dq[model_joint_slots[i]] = previous_wbc_reference[i].velocity;
            }
          }
          record.normal_bounds = force_bounds;
          record.next_mode = policy.next_contact_mode;
          record.time_to_change = policy.time_to_contact_change_s;
          record.probe_plus_one = probe_leg ? *probe_leg + 1 : 0;
          record.forward_correction = output.stance_forward_correction_mps2;
          record.weight_n = weight_n;
          record.correction_n = mass_kg * config.max_contact_force_feedback_az_mps2;
          std::copy_n(policy.input.begin(), 12, record.evaluated.begin());
          record.nominal = policy.nominal_contact_forces_valid ? policy.nominal_contact_forces : record.evaluated;
          record.previous_force = last_valid_contact_reference;
          record.feasible = pre_transfer;
          record.missing_n = output.missing_load_n;
          record.allocation_us = output.transfer_compute_us;
          if (overlap) record.flags |= 32u;
          if (config.redistribute_trot_load) record.flags |= 64u;
          for (std::size_t leg=0; leg<4; ++leg) {
            std::copy_n(transfer_feet[leg].begin(), 3, record.feet.begin()+3*leg);
            if (!landing_kinematics[leg]) continue;
            record.landing_mask |= 1u << leg;
            std::copy_n(landing_kinematics[leg]->first.data(), 3, record.landing.begin()+6*leg);
            std::copy_n(landing_kinematics[leg]->second.data(), 3, record.landing.begin()+6*leg+3);
          }
          record.contact_motion_weights = motion_weights;
          std::copy_n(feedforward_bounds.data(), kJointCount, record.torque_bounds.begin());
          std::copy_n(pd_nominal.data(), kJointCount, record.pd_nominal.begin());
          std::copy_n(pd_lower.data(), kJointCount, record.pd_lower.begin());
          std::copy_n(pd_upper.data(), kJointCount, record.pd_upper.begin());
          if (wbc->lastSolverSucceeded() && solution.size() == static_cast<Eigen::Index>(record.solution.size())) {
            record.flags |= 8u;
            std::copy_n(solution.data(), record.solution.size(), record.solution.begin());
          }
          replay_writer->tryPush(record);
        }
      }
#ifdef CUSTOM_DOG_TIMING_PROBE
      auto& probe = timing_probe::last_wbc_probe;
      probe = {};
      probe.measured = wbc->lastSolverMetrics();
      probe.equality_residual = wbc->lastEqualityResidual();
      probe.inequality_violation = wbc->lastInequalityViolation();
      if (wbc_reference) {
        const auto reference_solution = wbc_reference->update(desired_state, desired_input, measured_rbd_state,
                                                             wbc_mode, period_seconds);
        probe.compared = true;
        probe.reference = wbc_reference->lastSolverMetrics();
        probe.reference_equality_residual = wbc_reference->lastEqualityResidual();
        probe.reference_inequality_violation = wbc_reference->lastInequalityViolation();
        const bool matching = solution.size() == reference_solution.size() && solution.allFinite() && reference_solution.allFinite();
        probe.max_solution_difference = matching ? (solution-reference_solution).lpNorm<Eigen::Infinity>() : std::numeric_limits<double>::infinity();
        probe.max_torque_difference = matching ? (solution.tail(kJointCount)-reference_solution.tail(kJointCount)).lpNorm<Eigen::Infinity>() : std::numeric_limits<double>::infinity();
        probe.objective_relative_difference = std::abs(probe.measured.objective-probe.reference.objective) /
            std::max(1.0, std::abs(probe.reference.objective));
        probe.comparison_ok = matching && wbc->lastSolverSucceeded() && wbc_reference->lastSolverSucceeded() &&
            probe.equality_residual <= 1e-3 && probe.inequality_violation <= 1e-4 &&
            probe.reference_equality_residual <= 1e-3 && probe.reference_inequality_violation <= 1e-4 &&
            probe.max_torque_difference <= 1e-3 && probe.objective_relative_difference <= 1e-5;
      }
#endif
      output.equality_residual = wbc->lastEqualityResidual();
      output.inequality_violation = wbc->lastInequalityViolation();
      output.raw_base_az_task_rhs_mps2 = wbc->lastBaseVerticalAccelerationTarget();
      output.nominal_height_correction_mps2 = wbc->lastNominalHeightCorrection();
      // 求解器返回成功还不足以使用结果：同时检查有限性和约束残差，
      // 再逐关节复核力矩。失败时由上层决定短时回退或锁存故障。
      output.valid = wbc->lastSolverSucceeded() &&
                     solution.size() == static_cast<Eigen::Index>(
                         interface->getCentroidalModelInfo().generalizedCoordinatesNum +
                         3 * kLegCount + kJointCount) &&
                     solution.allFinite() &&
                     std::isfinite(output.equality_residual) &&
                     std::isfinite(output.inequality_violation) &&
                     output.equality_residual <= 1e-3 &&
                     output.inequality_violation <= 1e-4;
      if (!output.valid) {
        return reject();
      }
      // WbcBase uses q=[world xyz, ZYX, joints], so solution(2) is world z
      // acceleration. Read the existing solution without recomputing any task.
      output.qp_base_az_mps2 = solution(2);
      output.joint_acceleration_coupling_az_mps2 =
          wbc->lastBaseVerticalJointAccelerationCoupling().dot(solution.segment(6, kJointCount));
      output.task_base_az_mps2 = output.raw_base_az_task_rhs_mps2 -
          output.joint_acceleration_coupling_az_mps2;
      output.qp_base_az_residual_mps2 =
          output.qp_base_az_mps2 - output.task_base_az_mps2;

      const auto command_joint_positions =
          ocs2::centroidal_model::getJointAngles(
              desired_state, interface->getCentroidalModelInfo());
      const auto command_joint_velocities =
          ocs2::centroidal_model::getJointVelocities(
              desired_input, interface->getCentroidalModelInfo());
      // QP 解的尾部是模型顺序力矩；q/dq 取通过全部验收的同一参考。
      // 在这里统一转换回硬件顺序，kp/kd 留给控制器的模式与交接逻辑设置。
      const auto joint_torques = solution.tail(kJointCount);
      for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto joint_id = model.getJointId(std::string(kJointNames[i]));
        const std::size_t model_slot =
            static_cast<std::size_t>(model_joint_slots[i]);
        if (std::abs(joint_torques(model_slot)) >
            model.effortLimit(model.joints[joint_id].idx_v()) + 1e-6) {
          return reject();
        }
        output.command.position[i] = command_joint_positions(model_slot);
        output.command.velocity[i] = command_joint_velocities(model_slot);
        previous_wbc_reference[i] = {output.command.position[i], output.command.velocity[i]};
        output.command.effort[i] = config.host_total_torque_command
            ? joint_torques(model_slot) - host_sample_pd[i]
            : joint_torques(model_slot);
        // In host mode this residual can exceed the physical field cap: only
        // residual+PD is sent, after final handoff and total bounding. The QP
        // total above, rather than this unsent decomposition, was validated.
        if (!std::isfinite(output.command.effort[i])) {
          return reject();
        }
        output.command.kp[i] = pd_reference.kp[i];
        output.command.kd[i] = pd_reference.kd[i];
        if (config.cycle_trace_enabled) {
          output.trace_qp_torque[i] = joint_torques(model_slot);
          output.trace_pd_nominal[i] = pd_nominal(model_slot);
          output.trace_pd_lower[i] = pd_lower(model_slot);
          output.trace_pd_upper[i] = pd_upper(model_slot);
        }
      }
      const auto force_offset = interface->getCentroidalModelInfo().generalizedCoordinatesNum;
      for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        output.qp_fz_n[leg] = solution(force_offset + 3 * leg + 2);
      }
      for (std::size_t i = 0; i < last_valid_contact_reference.size(); ++i) {
        last_valid_contact_reference[i] = desired_input(i);
      }
      // Keep the original solution in trace_qp_torque and previous_model_ff.
      // Window-budget and host-torque profiles require their own exact QP output.
      if (!previous_wbc_reference_valid) diagonal_transition.Reset();
      const bool direct_trot = config.trot_double_support_s == 0. && config.contact_force_ramp_s == 0. &&
          !stop_contact.active && !config.host_total_torque_command &&
          config.motor_pd_window_model.horizon_seconds == 0. && wbc_mode == policy.mode;
      diagonal_transition.Apply(direct_trot ? wbc_mode : kStanceMode, period_seconds,
                                config.trot_feedforward_transition_s, measured_joints,
                                effort_limits, output.command);
      if (handoff_enabled) {
        previous_phase = phase_allowed && !stop_balancing_forces ? phase : Handoff{};
        std::copy_n(solution.data() + force_offset, previous_qp_force.size(), previous_qp_force.begin());
      }
      previous_wbc_reference_valid = true;
      if (continuity_enabled) {
        previous_established_mode = established_diagonal ? wbc_mode : 0;
        std::copy_n(joint_torques.data(), kJointCount, previous_model_ff.begin());
      }
      return output;
    } catch (const std::exception& exception) {
      {
        std::lock_guard<std::mutex> lock(error_mutex);
        last_error = exception.what();
      }
      return reject();
    }
  }

  NmpcBackendConfig config;
  diagnostics::ControllerCycleRecord reference_trace;
  std::unique_ptr<diagnostics::CycleTrace<diagnostics::WbcReplayRecord>> replay_writer;
  std::uint64_t replay_sequence{};
  bool configured_flag = false;
  std::atomic_bool running{false};
  std::atomic_bool solver_healthy{false};
  std::atomic_bool observation_ready{false};
  std::atomic<double> latest_observation_time{-1.0};
  std::atomic<std::uint64_t> requested_epoch{0};
  std::atomic<std::uint64_t> completed_epoch{0};
  std::atomic<double> last_solve_time_ms{0.0};
  std::atomic<double> last_policy_steady_seconds{-1.0};
  std::uint64_t policy_sequence = 0;
  double active_policy_seconds = -1.0;
  std::thread worker;
  std::mutex worker_mutex;
  std::condition_variable worker_cv;
  std::mutex target_mutex;
  std::optional<ocs2::TargetTrajectories> pending_target;
  mutable std::mutex error_mutex;
  std::string last_error;

  Eigen::Vector2d heading_speed = Eigen::Vector2d::Zero();
  double yaw_rate = 0.;
  TouchdownTargets pending_touchdown;  // paired with pending_target under target_mutex
  std::shared_ptr<TouchdownTargets> solve_touchdown;
  std::unique_ptr<ModelCachedLeggedInterface> interface;
  std::unique_ptr<ocs2::SqpMpc> mpc;
  std::unique_ptr<ocs2::MPC_MRT_Interface> mrt;
  std::shared_ptr<GaitCommandModule> gait_module;
  std::unique_ptr<ocs2::CentroidalModelRbdConversions> rbd_conversions;
  std::unique_ptr<ocs2::PinocchioEndEffectorKinematics> end_effector_kinematics;
  std::unique_ptr<legged::WeightedWbc> wbc;
  std::unique_ptr<StopLandingReference> stop_landing_reference;
  std::unique_ptr<ocs2::PinocchioInterface> stop_support_model;
#ifdef CUSTOM_DOG_TIMING_PROBE
  std::unique_ptr<legged::WeightedWbc> wbc_reference;
#endif
  bool previous_quiet = false;
  std::uint64_t previous_policy = 0;
  double smooth_remaining = 0.;
  ContactForceRamp contact_force_ramp;
  TrotFeedforwardTransition diagonal_transition;
  RearTouchdownHandoff rear_touchdown_handoff;
  JointVelocityReferenceLimiter velocity_reference_limiter;
  std::array<StanceJointReference, kJointCount> previous_wbc_reference{};
  std::array<SwingCalfBrake, kLegCount> swing_calf_brakes{};
  bool previous_wbc_reference_valid = false;
  bool handoff_enabled{};
  Handoff previous_phase{};
  ContactForces previous_qp_force{};
  std::size_t previous_established_mode{};
  std::array<double, kJointCount> previous_model_ff{};
  bool blend_planted_reference = false;
  ContactForces last_valid_contact_reference{};
  bool stop_force_active = false;
  bool stop_balancing_forces = false;
  bool stop_tripod_balancing_eligible = false;
  std::size_t stop_tripod_mode = 0;
  double stop_tripod_dwell_s = 0.0;
  std::array<int, kJointCount> model_joint_slots{};
  ocs2::SystemObservation observation;
  bool has_yaw = false;
  double previous_yaw = 0.0;
  bool target_reference_initialized = false;
  bool yaw_command_was_active = false;
  VelocityCommand swing_command{};
  double target_cross_track_error_m = 0.0;
  Eigen::Vector2d target_position_world = Eigen::Vector2d::Zero();
  double target_heading_yaw = 0.0;
  double target_heading_update_time = 0.0;
};

NmpcBackend::NmpcBackend() : impl_(std::make_unique<Impl>()) {}
NmpcBackend::~NmpcBackend() = default;

ModelValidationResult NmpcBackend::Configure(const NmpcBackendConfig& config) {
  return impl_->Configure(config);
}
void NmpcBackend::Start() { impl_->Start(); }
void NmpcBackend::Stop() { impl_->Stop(); }
void NmpcBackend::InvalidateObservation() { impl_->InvalidateObservation(); }
ocs2::vector_t NmpcBackend::UpdateObservation(
    const EstimatedState& estimate, const JointSample& joints,
    double observation_time, std::size_t planned_mode) {
  return impl_->UpdateObservation(estimate, joints, observation_time, planned_mode);
}
void NmpcBackend::SetVelocityCommand(
    const VelocityCommand& command, bool reanchor_position,
    bool reanchor_heading) {
  impl_->SetVelocityCommand(
      command, reanchor_position, reanchor_heading);
}
void NmpcBackend::RequestGait(bool trot, const VelocityCommand& start_intent) {
  if (impl_->gait_module) {
    impl_->gait_module->Request(trot ? TrotStartRequest(start_intent) : GaitRequest::Stance);
  }
}
void NmpcBackend::CancelPendingTrot() {
  if (impl_->gait_module) impl_->gait_module->Request(GaitRequest::CancelStart);
}
bool NmpcBackend::EvaluatePolicy(double now_seconds, PolicySample& output) {
  return impl_->EvaluatePolicy(now_seconds, output);
}

void NmpcBackend::FillCycleTraceReferences(diagnostics::ControllerCycleRecord& output) const {
  if (impl_->gait_module) impl_->gait_module->Trace(output);
  const auto& source = impl_->reference_trace;
  output.flags |= source.flags | (impl_->config.nominal_joint_reference ? 256 : 0);
  output.query_time_s = source.query_time_s;
  output.source_observation_s = source.source_observation_s;
  output.policy_first_time_s = source.policy_first_time_s;
  output.policy_last_time_s = source.policy_last_time_s;
  output.node_left_time_s = source.node_left_time_s;
  output.node_right_time_s = source.node_right_time_s;
  output.policy_position = source.policy_position;
  output.policy_velocity = source.policy_velocity;
  output.nominal_position = source.nominal_position;
  output.nominal_velocity = source.nominal_velocity;
  output.previous_nominal_position = source.previous_nominal_position;
  output.previous_nominal_velocity = source.previous_nominal_velocity;
  output.node_left_position = source.node_left_position;
  output.node_right_position = source.node_right_position;
  output.node_left_velocity = source.node_left_velocity;
  output.node_right_velocity = source.node_right_velocity;
}
WbcOutput NmpcBackend::ComputeWbc(
    const PolicySample& policy, const ocs2::vector_t& measured_rbd_state,
    double period_seconds, bool stable_stance,
    const StanceContactTransferOutput& stop_contact,
    std::optional<StanceHeightReference> recovery, double stance_forward_correction_mps2) {
  return impl_->ComputeWbc(policy, measured_rbd_state, period_seconds, stable_stance,
                           stop_contact, recovery, stance_forward_correction_mps2);
}
bool NmpcBackend::configured() const { return impl_->configured_flag; }
bool NmpcBackend::solverHealthy() const {
  return impl_->solver_healthy.load(std::memory_order_acquire);
}
double NmpcBackend::lastSolveTimeMs() const {
  return impl_->last_solve_time_ms.load(std::memory_order_acquire);
}
double NmpcBackend::policyAgeSeconds(double now_seconds) const {
  if (impl_->config.use_sim_time) {
    const double stamp = impl_->active_policy_seconds;
    return stamp < 0.0 || !std::isfinite(now_seconds) || now_seconds < stamp
        ? std::numeric_limits<double>::infinity() : now_seconds - stamp;
  }
  const double stamp =
      impl_->last_policy_steady_seconds.load(std::memory_order_acquire);
  return stamp < 0.0 ? std::numeric_limits<double>::infinity()
                     : std::max(0.0, SteadyNowSeconds() - stamp);
}
std::string NmpcBackend::lastError() const {
  std::lock_guard<std::mutex> lock(impl_->error_mutex);
  return impl_->last_error;
}
double NmpcBackend::targetCrossTrackErrorMeters() const {
  return impl_->target_cross_track_error_m;
}
const ocs2::PinocchioInterface& NmpcBackend::pinocchioInterface() const {
  if (!impl_->interface) {
    throw std::logic_error("NMPC backend is not configured");
  }
  return impl_->interface->getPinocchioInterface();
}
const ocs2::CentroidalModelInfo& NmpcBackend::modelInfo() const {
  if (!impl_->interface) {
    throw std::logic_error("NMPC backend is not configured");
  }
  return impl_->interface->getCentroidalModelInfo();
}

}  // namespace custom_dog_control
