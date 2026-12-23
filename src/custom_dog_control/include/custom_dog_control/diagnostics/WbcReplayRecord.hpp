#pragma once

#include <array>
#include <cstdint>

namespace custom_dog_control::diagnostics {

// Type 3, all WBC solves including stance and parking. Solver arguments retain model
// joint order. Forces use the configured contact order FR, FL, RR, RL.
struct WbcReplayRecord {
  std::uint64_t sequence{}, policy_sequence{}, mode{}, flags{};
  // flags: 1 previous joint velocity valid, 2 height reference valid,
  // 4 joint acceleration decision used, 8 successful QP, 16 eligible previous support FF,
  // 32 overlap, 64 load redistribution, 128 simulation parked feedback trial.
  double time{}, period{}, nominal_height{}, height_limit{};
  double reference_height{}, reference_vz{}, motion_height_limit{};
  std::array<double, 24> state{}, input{};
  std::array<double, 36> measured{};
  std::array<double, 12> previous_dq{}, torque_bounds{}, pd_nominal{}, pd_lower{}, pd_upper{};
  std::array<double, 4> normal_bounds{};
  std::array<double, 42> solution{};  // physical decision, before conversion to motor fields
  std::array<double, 12> previous_ff{};
  double continuity_weight{};
  std::array<double, 4> contact_motion_weights{};
  double normal_force_weight{-1.0};
  std::uint64_t next_mode{}, probe_plus_one{}, landing_mask{};
  double time_to_change{}, forward_correction{}, weight_n{}, correction_n{};
  std::array<double, 12> nominal{}, evaluated{}, previous_force{}, feet{}, feasible{};
  std::array<double, 24> landing{};  // world position and velocity per foot
  double missing_n{}, allocation_us{};
};
static_assert(sizeof(WbcReplayRecord) == 2496);

}  // namespace custom_dog_control::diagnostics
