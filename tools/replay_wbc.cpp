// Offline only. Feed contiguous WBC_REPLAY_DTYPE records (without the segment
// header/footer) on stdin, after decoding the segment with analyze_cycle_trace.
#include <legged_wbc/WeightedWbc.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <pinocchio/multibody/model.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include "custom_dog_control/diagnostics/WbcReplayRecord.hpp"
#include "custom_dog_control/control/ControlTypes.hpp"
#include "custom_dog_control/control/TrotLoadTransfer.hpp"
#include "custom_dog_control/model/RobotModel.hpp"

namespace {
using custom_dog_control::diagnostics::WbcReplayRecord;
using ocs2::vector_t;

template <std::size_t N>
auto vectorMap(const std::array<double, N>& a) {
  return Eigen::Map<const vector_t>(a.data(), N);
}

// Observe tasks only on the offline path. Re-forming the base task advances
// inputLast_, so restore its original history before running production code.
class ReplayWbc : public legged::WeightedWbc {
 public:
  using WeightedWbc::WeightedWbc;
  legged::Task base, swing;
  void seed(const WbcReplayRecord& r) {
    inputHistoryInitialized_ = r.flags & 1;
    inputLast_ = vectorMap(r.input);
    inputLast_.tail(12) = vectorMap(r.previous_dq);
  }
  std::string active(const vector_t& sol) {
    std::string names;
    auto identify = [&](const legged::Task& task, const char* prefix, bool joint_limits) {
      const vector_t slack = task.f_ - task.d_.leftCols(sol.size()) * sol;
      for (int i = 0; i < slack.size(); ++i) {
        // Joint braking rows can use nonnegative slacks. Identify active or
        // violated physical rows before slacks; omit cone padding/zero rows.
        if (joint_limits && i % 4 >= 2) continue;
        if (slack(i) <= 1e-5 && task.d_.row(i).head(sol.size()).squaredNorm() > 0.) {
          if (!names.empty()) names += '|';
          names += prefix + std::to_string(i);
        }
      }
    };
    identify(formulateTorqueLimitsTask(), "torque", false);
    identify(formulateFrictionConeTask(), "cone", false);
    identify(formulateJointLimitsTask(), "joint", true);
    return names;
  }
 protected:
  legged::Task formulateWeightedTasks(const vector_t& s, const vector_t& u, double dt) override {
    const auto saved = inputLast_;
    const bool valid = inputHistoryInitialized_;
    base = formulateBaseAccelTask(s, u, dt);
    swing = formulateSwingLegTask();
    inputLast_ = saved;
    inputHistoryInitialized_ = valid;
    return WeightedWbc::formulateWeightedTasks(s, u, dt);
  }
};

double residual(const legged::Task& task, const vector_t& sol) {
  return (task.a_.leftCols(sol.size()) * sol - task.b_).norm();
}

int run(int argc, char** argv) {
  if (argc < 3) {
    throw std::invalid_argument("usage: replay_wbc URDF TASK_INFO [--weight W] [--normal-weight W] [--legacy-proxy] < raw_records");
  }
  bool proxy = false, redistribute = false;
  std::optional<double> weight;
  std::optional<double> normalWeight;
  for (int i = 3; i < argc; ++i) {
    const std::string option = argv[i];
    if (option == "--redistribute") redistribute = true;
    else if (option == "--legacy-proxy") proxy = true;
    else if (option == "--weight" && i + 1 < argc) {
      weight = std::stod(argv[++i]);
      if (!std::isfinite(*weight) || *weight < 0. || *weight > legged::WeightedWbc::maxSupportTorqueContinuityWeight) {
        throw std::invalid_argument("continuity weight must be in [0, 10]");
      }
    } else if (option == "--normal-weight" && i + 1 < argc) {
      normalWeight = std::stod(argv[++i]);
    } else throw std::invalid_argument("unknown replay argument: " + option);
  }
  custom_dog_control::RobotModel robot(argv[1], {});
  ocs2::CentroidalModelPinocchioMapping mapping(robot.info);
  ocs2::PinocchioEndEffectorKinematics feet(robot.pin, mapping,
      {"FR_foot", "FL_foot", "RR_foot", "RL_foot"});
  ocs2::CentroidalModelRbdConversions conversions(robot.pin, robot.info);
  ReplayWbc solver(robot.pin, robot.info, feet);
  solver.loadTasksSetting(argv[2], false);
  const auto& model = robot.pin.getModel();
  std::array<int, 12> slots{};
  for (std::size_t j = 0; j < slots.size(); ++j) {
    slots[j] = model.joints[model.getJointId(std::string(custom_dog_control::kJointNames[j]))].idx_v() - 6;
  }
  std::cout << std::setprecision(15)
            << "seq,time,mode,decision,valid,z,base_az,base_rhs_z,base_residual,swing_rhs,swing_residual,"
               "active,recorded_qp_delta,recorded_ff_delta";
  for (const auto* leg : {"FR", "FL", "RR", "RL"}) std::cout << ",fz_" << leg;
  for (auto name : custom_dog_control::kJointNames) std::cout << ",ff_" << name;
  std::cout << '\n';
  WbcReplayRecord r;
  std::size_t count = 0;
  std::uint64_t last_sequence = 0, last_mode = 0;
  std::array<std::array<double, 12>, 2> last_ff{};
  std::array<bool, 2> previous_valid{};
  while (std::cin.read(reinterpret_cast<char*>(&r), sizeof(r))) {
    if ((r.mode == 0 || r.mode > 15 || r.probe_plus_one > 4 || r.landing_mask > 15) || !std::isfinite(r.period) || r.period <= 0. ||
        r.period > .1 || !vectorMap(r.measured).allFinite() || !vectorMap(r.state).allFinite() ||
        !vectorMap(r.input).allFinite()) throw std::runtime_error("invalid solver snapshot");
    if (redistribute && (r.flags & 32)) {
      custom_dog_control::StanceFeet xy{};
      for (int i=0; i<4; ++i) std::copy_n(r.feet.data()+3*i,3,xy[i].begin());
      const auto a = custom_dog_control::RedistributeTrotLoad(r.feasible, r.nominal,
          r.previous_force, xy, r.normal_bounds, r.next_mode, r.weight_n, r.correction_n);
      if (!a) throw std::runtime_error("invalid contact geometry");
      std::copy_n(a->force.data(), 12, r.input.begin());
    }
    legged::WbcBase::StopLandingReferences landing{};
    for (int i=0; i<4; ++i) if (r.landing_mask & (1u<<i)) {
      landing[i] = std::make_pair(Eigen::Vector3d(r.landing.data()+6*i),
                                  Eigen::Vector3d(r.landing.data()+6*i+3));
    }
    solver.setStopLandingReferences(landing);
    solver.setStopProbeLeg(r.probe_plus_one ? std::make_optional<std::size_t>(r.probe_plus_one-1) : std::nullopt);
    solver.setStanceForwardAcceleration(r.forward_correction);
    vector_t state = vectorMap(r.state);
    if (proxy) {
      // Older hardware traces did not record desired momentum. A proxy must
      // be explicitly requested; its mismatch to the recorded FF is reported.
      state.head(6) = conversions.computeCentroidalStateFromRbdModel(vectorMap(r.measured)).head(6);
    }
    solver.setNominalHeightFeedback(r.nominal_height, r.height_limit);
    solver.setStanceHeightReference(r.flags & 2 ?
        std::make_optional(std::make_pair(r.reference_height, r.reference_vz)) : std::nullopt,
        r.motion_height_limit, (r.flags & 128u) != 0);
    solver.setJointTorqueUpperBounds(vectorMap(r.torque_bounds));
    solver.setMotorPdTorqueModel(vectorMap(r.pd_nominal), vectorMap(r.pd_lower), vectorMap(r.pd_upper));
    solver.setContactNormalForceUpperBounds(vectorMap(r.normal_bounds));
    solver.setContactMotionWeights(r.contact_motion_weights);
    solver.setContactNormalForceWeight(normalWeight.value_or(r.normal_force_weight));
    std::array<bool, 12> support{};
    for (std::size_t j = 0; j < slots.size(); ++j) support[slots[j]] = (r.mode & (8 >> (j / 3))) != 0;
    for (bool decision : {false, true}) {
      // Reproduce a captured production frame from its own history. With an
      // override, propagate this candidate's output only across verified
      // consecutive snapshots in the same diagonal.
      const bool continuing = weight && r.sequence == last_sequence + 1 && r.mode == last_mode;
      const auto& previous = continuing
          ? last_ff[decision] : r.previous_ff;
      const double scale = (r.flags & 16) && (!continuing || previous_valid[decision])
          ? std::min(1., .004 / r.period) : 0.;
      solver.setSupportTorqueContinuity(support, previous, weight ? *weight * scale : r.continuity_weight);
      solver.setUseJointAccelerationDecision(decision);
      solver.seed(r);
      const vector_t sol = solver.update(state, vectorMap(r.input), vectorMap(r.measured), r.mode, r.period);
      const bool valid = solver.lastSolverSucceeded() && sol.size() == 42 && sol.allFinite() &&
          solver.lastEqualityResidual() <= .001 && solver.lastInequalityViolation() <= .0001;
      std::cout << r.sequence << ',' << r.time << ',' << r.mode << ',' << decision << ',' << valid;
      previous_valid[decision] = valid;
      if (!valid) {
        for (int i = 0; i < 25; ++i) std::cout << ",nan";
        std::cout << '\n';
        continue;
      }
      const auto expected = vectorMap(r.solution);
      std::copy_n(sol.data() + 30, 12, last_ff[decision].begin());
      const auto delta = (sol - expected).eval();
      const double missing = std::numeric_limits<double>::quiet_NaN();
      std::cout << ',' << r.measured[5] << ',' << sol[2] << ',' << solver.base.b_(2)
                << ',' << residual(solver.base, sol) << ',' << solver.swing.b_.norm()
                << ',' << residual(solver.swing, sol) << ',' << solver.active(sol)
                << ',' << ((r.flags & 8) && !proxy ? delta.lpNorm<Eigen::Infinity>() : missing)
                << ',' << ((r.flags & 8) ? delta.tail(12).lpNorm<Eigen::Infinity>() : missing);
      for (int leg = 0; leg < 4; ++leg) std::cout << ',' << sol[20 + 3 * leg];
      for (const auto slot : slots) std::cout << ',' << sol[30 + slot];
      std::cout << '\n';
    }
    last_sequence = r.sequence;
    last_mode = r.mode;
    ++count;
  }
  if (!count || !std::cin.eof() || std::cin.gcount()) throw std::runtime_error("empty or partial snapshot stream");
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try { return run(argc, argv); }
  catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
