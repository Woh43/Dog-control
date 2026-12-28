#include <gtest/gtest.h>

#include "custom_dog_control/hardware/Calibration.hpp"

#include "custom_dog_control/controller/NmpcWbcController.hpp"
#include "custom_dog_control/control/GaitTransitionTiming.hpp"

namespace custom_dog_control {

// Drive the production gait supervisor with deterministic policy arrivals.
// No optimizer thread, hardware interfaces or motors are started.
class ParkingTransitionTest : public ::testing::Test {
 protected:
  using Phase = NmpcWbcController::GaitTransition;
  static constexpr double dt = .004;
  NmpcWbcController controller;
  double now = 1.;
  PolicySample policy;
  JoystickInput joy;
  VelocityCommand command;

  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    auto options = rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false)
        .start_parameter_event_publisher(false).allow_undeclared_parameters(true)
        .automatically_declare_parameters_from_overrides(true);
    ASSERT_EQ(controller.init("parking_transition_test", "", options), controller_interface::return_type::OK);
    controller.backend_ = std::make_unique<NmpcBackend>();
    controller.hardware_mode_ = "real";
    controller.stop_contact_transfer_enabled_ = true;
    controller.stop_height_recovery_enabled_ = true;
    controller.estimate_.valid = true;
    controller.estimate_.position.z() = .34;
    controller.estimate_.foot_vertical.valid = true;
    controller.mode_ = OperatingMode::STAND_UP;
    controller.TransitionTo(OperatingMode::MPC_STANCE, now);
    EXPECT_FALSE(controller.stance_height_recovery_.active());
    policy.valid = true;
    policy.mode = policy.next_contact_mode = kStanceMode;
    policy.sequence = 1;
  }

  void Step() {
    now += dt;
    joy.stamp_seconds = now;
    controller.selected_velocity_intent_ = command;
    controller.UpdateLocomotionSupervisor(now, command, joy, policy, true, dt);
    // A solved WBC in this diagonal is what supplies the parking seed.
    if (controller.mode_ == OperatingMode::MPC_TROT && IsTrotMode(policy.mode)) {
      controller.last_wbc_trot_diagonal_ = policy.mode;
    }
  }

  HybridJointCommand hybrid;
  void Apply(JoystickModeRequest request) {
    now += dt;
    joy.stamp_seconds = now;
    joy.requested_mode = request;
    joy.calibration_button_valid = true;
    hybrid = {};
    WbcOutput wbc;
    controller.ApplyStateMachine(now, dt, joy, policy, true, hybrid, wbc);
  }

  void CalibrateForReturn() {
    SafetyLimits limits;
    limits.lower_position.fill(-3.);
    limits.upper_position.fill(3.);
    limits.effort_limit.fill(23.7);
    controller.safety_monitor_ = std::make_unique<SafetyMonitor>(limits);
    controller.joints_state_.valid.fill(1.);
    controller.calibrated_ = true;
    controller.TransitionTo(OperatingMode::CALIBRATION, now);
    for (std::size_t i = 0; i < kJointCount; ++i) {
      controller.joints_state_.position[i] = kProneCalibrationPose[i % 3];
    }
    // A non-default calibrated sample must win over both hardcoded and simulation poses.
    controller.joints_state_.position[6] = .012;
    Apply(JoystickModeRequest::NONE);
    ASSERT_EQ(controller.mode_, OperatingMode::PASSIVE);
    ASSERT_TRUE(controller.prone_return_.hasTarget());
    controller.joints_state_.position = kDefaultNominalJointPositions;
    controller.stand_up_joint_positions_ = kDefaultNominalJointPositions;
    controller.TransitionTo(OperatingMode::STAND_UP, now);
  }

  void CheckReturn(bool estop, bool blocked) {
    CalibrateForReturn();
    Apply(JoystickModeRequest::PASSIVE);
    ASSERT_EQ(controller.mode_, OperatingMode::LIE_DOWN);
    for (int i = 0; i < 1050 && controller.mode_ == OperatingMode::LIE_DOWN; ++i) {
      if (estop && i == 80) {
        Apply(JoystickModeRequest::ESTOP);
        break;
      }
      Apply(i < 50 || blocked ? JoystickModeRequest::PASSIVE : JoystickModeRequest::NONE);
      if (controller.mode_ != OperatingMode::LIE_DOWN) break;
      for (std::size_t j = 0; j < kJointCount; ++j) {
        EXPECT_GE(hybrid.kp[j], 0.);
        EXPECT_LE(hybrid.kp[j], 200.);
        EXPECT_DOUBLE_EQ(hybrid.velocity[j], 0.);
        if (i > 65) EXPECT_DOUBLE_EQ(hybrid.effort[j], 0.);
        if (!blocked) {
          EXPECT_LE(std::abs(hybrid.position[j] - controller.joints_state_.position[j]), .005);
          controller.joints_state_.position[j] = hybrid.position[j];
        }
      }
    }
    if (blocked || estop) {
      ASSERT_EQ(controller.mode_, OperatingMode::FAULT);
      EXPECT_FALSE(controller.prone_return_.hasTarget());
      Apply(JoystickModeRequest::PASSIVE);
      EXPECT_EQ(controller.mode_, OperatingMode::FAULT);  // held B cannot reset
      Apply(JoystickModeRequest::NONE);
      Apply(JoystickModeRequest::PASSIVE);
      EXPECT_EQ(controller.mode_, OperatingMode::PASSIVE);
      EXPECT_TRUE(controller.requires_recalibration_);
      EXPECT_TRUE(controller.reset_calibration_pending_);
      return;
    }
    EXPECT_EQ(controller.mode_, OperatingMode::PASSIVE);
    EXPECT_FALSE(controller.requires_recalibration_);
    EXPECT_NEAR(controller.joints_state_.position[6], .012, 1e-12);
    EXPECT_NEAR(controller.joints_state_.position[11], kProneCalibrationPose[2], 1e-12);
    Apply(JoystickModeRequest::STANCE);
    EXPECT_EQ(controller.mode_, OperatingMode::PASSIVE);
    Apply(JoystickModeRequest::NONE);
    EXPECT_FALSE(controller.require_stand_release_);
  }

  void CheckProneRecovery(JoystickModeRequest interruption, bool stuck, bool stale = false) {
    CheckReturn(false, false);
    auto limits = controller.safety_monitor_->limits();
    const double lower = -162. * kDegreesToRadians;
    for (unsigned i = 2; i < 12; i += 3) limits.lower_position[i] = lower;
    controller.safety_monitor_ = std::make_unique<SafetyMonitor>(limits);
    auto& state = controller.joints_state_;
    ASSERT_TRUE(controller.CheckStandEntry(now));
    state.position[8] = lower - .013;
    EXPECT_FALSE(controller.CheckStandEntry(now));
    EXPECT_EQ(controller.mode_, OperatingMode::PASSIVE);
    Apply(JoystickModeRequest::NONE);
    state.position[8] = -162.519 * kDegreesToRadians;
    state.position[2] = lower - .009;
    EXPECT_FALSE(controller.CheckStandEntry(now));  // Multiple joints are never exempt.
    EXPECT_EQ(controller.mode_, OperatingMode::PASSIVE);
    Apply(JoystickModeRequest::NONE);
    state.position[2] = -161.665 * kDegreesToRadians;
    ASSERT_FALSE(controller.CheckStandEntry(now));
    ASSERT_EQ(controller.mode_, OperatingMode::STAND_RECOVERY);
    ASSERT_EQ(controller.recovering_calf_, 8U);
    for (int i = 0; i < 22; ++i) {
      Apply(JoystickModeRequest::STANCE);
      EXPECT_GT(hybrid.kp[8], 0.);
      EXPECT_LE(hybrid.kp[8], 60.);
      EXPECT_LE(hybrid.kd[8], .5);
      EXPECT_GT(hybrid.position[8], lower);
      EXPECT_LE(hybrid.kp[8] * (hybrid.position[8] - state.position[8]), 1.2);
      for (unsigned j = 0; j < 12; ++j) {
        EXPECT_EQ(hybrid.effort[j], 0.);
        if (j != 8) EXPECT_EQ(hybrid.kp[j] + hybrid.kd[j], 0.);
      }
    }
    if (stale || interruption != JoystickModeRequest::STANCE) {
      if (stale) {
        // A held button without another Joy message is not an operator hold.
        now += .12;
        WbcOutput wbc;
        EXPECT_FALSE(controller.ApplyStateMachine(now, dt, joy, policy, true, hybrid, wbc));
      } else {
        Apply(interruption);
      }
      EXPECT_EQ(controller.mode_, interruption == JoystickModeRequest::ESTOP
                                    ? OperatingMode::FAULT : OperatingMode::PASSIVE);
      EXPECT_FALSE(controller.recovering_calf_);
      return;
    }
    if (!stuck) state.position[8] = lower + .003;
    for (int i = 0; i < 90 && controller.mode_ == OperatingMode::STAND_RECOVERY; ++i) {
      Apply(JoystickModeRequest::STANCE);
      if (i < 9) EXPECT_EQ(controller.mode_, OperatingMode::STAND_RECOVERY);
    }
    EXPECT_EQ(controller.mode_, stuck ? OperatingMode::PASSIVE : OperatingMode::STAND_UP);
    EXPECT_FALSE(controller.recovering_calf_);
    if (stuck) EXPECT_TRUE(controller.require_stand_release_);
    else {
      EXPECT_DOUBLE_EQ(controller.stand_start_positions_[8], state.position[8]);
      EXPECT_GT(hybrid.kp[8], 0.);  // No disable pulse on the handoff sample.
    }
  }

  void CheckTrotMotorBudget() {
    // Bind controller commands to local memory only, without hardware or physics.
    std::array<double, kJointCount * 5 + 1> data{};
    std::vector<hardware_interface::CommandInterface> handles;
    handles.reserve(data.size());
    for (std::size_t i = 0; i < data.size(); ++i) {
      handles.emplace_back("test", std::to_string(i), &data[i]);
      controller.command_interfaces_.emplace_back(handles.back());
      if (i < kJointCount * 5) controller.command_interface_indices_[i / 5][i % 5] = i;
    }
    controller.system_command_interface_indices_[0] = kJointCount * 5;
    controller.hardware_mode_ = "fortress_hybrid";
    controller.joints_state_.valid.fill(1.);
    SafetyLimits limits;
    limits.effort_limit.fill(23.7);
    controller.safety_monitor_ = std::make_unique<SafetyMonitor>(limits);
    controller.trot_thigh_torque_reserve_nm_ = 3.;
    HybridJointCommand input{};
    input.position.fill(.1);
    input.velocity.fill(1.);
    input.kp.fill(40.);
    input.kd.fill(2.);
    input.effort.fill(17.);
    for (auto mode : {OperatingMode::STAND_UP, OperatingMode::MPC_TROT, OperatingMode::MPC_STANCE}) {
      controller.mode_ = mode;
      controller.WriteHybridCommand(input, true);
      for (std::size_t j = 0; j < kJointCount; ++j) {
        const double expected = mode == OperatingMode::MPC_TROT && j % 3 == 1 ? 20.7 / 23. : 1.;
        EXPECT_DOUBLE_EQ(data[5*j], .1);
        EXPECT_DOUBLE_EQ(data[5*j+1], 1.);
        EXPECT_NEAR(data[5*j+2], 17. * expected, 1e-10);
        EXPECT_NEAR(data[5*j+3], 40. * expected, 1e-10);
        EXPECT_NEAR(data[5*j+4], 2. * expected, 1e-10);
        EXPECT_NEAR(controller.motor_pd_window_budget_.scale[j], expected, 1e-10);
      }
    }
    controller.command_interfaces_.clear();
  }

  void CheckReverseRelease() {
    controller.TransitionTo(OperatingMode::MPC_TROT, now);
    controller.trot_enabled_ = true;
    controller.joystick_deceleration_xy_ = .65;
    controller.joystick_reverse_stop_deceleration_ = 1.30;
    controller.joystick_limits_.vx_reverse = 1.;
    const auto release = [&](double vx, double vy, double target) {
      joy.stamp_seconds = now;
      joy.active = joy.velocity.active = true;
      joy.velocity.vx = vx;
      controller.SelectVelocityCommand(joy, {}, now, dt);
      controller.last_submitted_velocity_ = controller.limited_command_ = {vx, vy, 0., now, true};
      joy.active = target != 0.;
      joy.velocity.vx = target;
      return controller.SelectVelocityCommand(joy, {}, now, dt);
    };
    EXPECT_NEAR(release(-.6, 0., 0.).vx, -.6 + 1.30 * dt, 1e-9);
    EXPECT_NEAR(release(-.6, .2, 0.).vx, -.6 + .65 * dt, 1e-9);
    EXPECT_NEAR(release(-.6, 0., -.2).vx, -.6 + .65 * dt, 1e-9);
    EXPECT_NEAR(release(-.6, 0., .2).vx, -.6 + .65 * dt, 1e-9);
    EXPECT_NEAR(release(.4, 0., 0.).vx, .4 - .65 * dt, 1e-9);
    controller.joystick_reverse_stop_deceleration_ = 0.;
    EXPECT_NEAR(release(-.6, 0., 0.).vx, -.6 + .65 * dt, 1e-9);
  }

  void CheckManualParking() {
    CalibrateForReturn();
    controller.TransitionTo(OperatingMode::MPC_TROT, now);
    controller.trot_enabled_ = true;
    policy.mode = kTrotFrRlMode;
    // The fixture has no measured RBD state or optimizer. The real request
    // and gait supervisor can still be exercised without computing a WBC.
    Apply(JoystickModeRequest::PASSIVE);
    ASSERT_TRUE(controller.prone_return_.pending());
    EXPECT_FALSE(controller.trot_enabled_);
    joy.requested_mode = JoystickModeRequest::TROT;
    joy.active = joy.velocity.active = true;
    joy.velocity.vx = .7;
    for (int j = 0; j < 90; ++j) {
      joy.stamp_seconds = now;
      command = controller.SelectVelocityCommand(joy, {}, now, dt);
      EXPECT_DOUBLE_EQ(command.vx, 0.);
      Step();
      ASSERT_EQ(controller.mode_, OperatingMode::MPC_TROT);
      EXPECT_FALSE(controller.trot_enabled_);
    }
    EXPECT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
    now += .4;
    WbcOutput wbc;
    controller.ApplyStateMachine(now, dt, joy, policy, true, hybrid, wbc);
    EXPECT_FALSE(controller.prone_return_.pending());
    EXPECT_EQ(controller.mode_, OperatingMode::MPC_TROT);
  }

  void CheckStanceStart() {
    controller.posture_recovery_ = true;
    auto& feet = controller.estimate_.foot_vertical;
    feet.rear_knee_clearance_m = .012;
    joy.requested_mode = JoystickModeRequest::TROT;
    command.vx = .1;
    command.active = true;
    auto observe = [&](int cycles, double front) {
      for (int i = 0; i < cycles; ++i) {
        controller.stance_support_guard_.Observe(true, 0., feet.rear_knee_clearance_m, front, .09, dt);
        Step();
      }
    };
    observe(70, .4);
    EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    feet.rear_knee_clearance_m = .12;
    observe(70, .10);
    EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    EXPECT_EQ(controller.mode_, OperatingMode::MPC_STANCE);
    EXPECT_TRUE(controller.stance_support_guard_.recovering());
    observe(24, .4);
    EXPECT_FALSE(controller.stance_support_guard_.ready());
    observe(41, .4);
    ASSERT_EQ(controller.gait_transition_, Phase::STARTING_TROT);
    // Reject a low knee even after a qualified request. A racing diagonal
    // must still use the contact transfer rather than reuse old anchors.
    feet.rear_knee_clearance_m = .05;
    Step();
    EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    policy.mode = kTrotFrRlMode;
    ++policy.sequence;
    Step();
    EXPECT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
  }

  void CheckStepDoesNotRearmReverse() {
    controller.guarded_rearm_ = controller.reverse_from_joy_ = true;
    controller.reverse_motion_guard_.RequireNeutral();
    joy.velocity.active = true;
    for (bool stepping : {true, false}) {
      joy.step_in_place = joy.active = stepping;
      for (int k = 0; k < 40; ++k) {
        now += dt;
        joy.stamp_seconds = now;
        controller.SelectVelocityCommand(joy, {}, now, dt);
      }
      EXPECT_EQ(controller.reverse_motion_guard_.waitingNeutral(), stepping);
    }
  }

  void CheckStepping(bool timeout) {
    joy.active = joy.velocity.active = joy.step_in_place = true;
    const auto tick = [&](bool fresh) {
      if (fresh) joy.stamp_seconds = now;
      command = controller.SelectVelocityCommand(joy, {}, now, dt);
      Step();
      EXPECT_DOUBLE_EQ(command.vx, 0.);
      EXPECT_DOUBLE_EQ(command.vy, 0.);
    };
    for (int i = 0; i < 50; ++i) tick(true);
    ASSERT_EQ(controller.gait_transition_, Phase::NONE);  // Unarmed.
    joy.requested_mode = JoystickModeRequest::TROT;
    for (int i = 0; i < 45; ++i) tick(true);
    ASSERT_EQ(controller.gait_transition_, Phase::STARTING_TROT);
    joy.requested_mode = JoystickModeRequest::NONE;
    policy.mode = kTrotFlRrMode;
    ++policy.sequence;
    for (int i = 0; i < 260; ++i) tick(true);
    ASSERT_EQ(controller.mode_, OperatingMode::MPC_TROT);
    EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    EXPECT_FALSE(controller.parking_steps_.active());
    if (timeout) {
      joy.stamp_seconds = now - 1.;
      command = controller.SelectVelocityCommand(joy, {}, now, dt);
    } else {
      joy.active = joy.step_in_place = false;
      command = controller.SelectVelocityCommand(joy, {}, now, dt);
    }
    for (int i = 0; i < 100; ++i) Step();
    ASSERT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
  }

  void RequestStart() {
    if (controller.posture_recovery_) {
      controller.estimate_.foot_vertical.rear_knee_clearance_m = .12;
      // Step exercises only the supervisor, so supply the preceding WBC history.
      for (int i = 0; i < 26; ++i)
        controller.stance_support_guard_.Observe(true, 0., .12, .4, .01, dt);
    }
    joy.requested_mode = JoystickModeRequest::TROT;
    command.vx = .1;
    command.active = true;
    for (int i = 0; i < 40; ++i) Step();
    ASSERT_EQ(controller.gait_transition_, Phase::STARTING_TROT);
  }

  void FinishParking() {
    ASSERT_EQ(controller.mode_, OperatingMode::MPC_TROT);
    ASSERT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
    EXPECT_FALSE(controller.stance_height_recovery_.active());
    policy.mode = policy.next_contact_mode = kStanceMode;
    controller.estimate_.foot_vertical.height_m[0] = .05;  // Returning FR is high.
    Step();  // Same sequence cannot confirm the standing request.
    EXPECT_FALSE(controller.stop_contact_transfer_.output().active);
    ++policy.sequence;
    for (int i = 0; i < 80; ++i) Step();
    EXPECT_TRUE(controller.stop_contact_transfer_.output().active);
    EXPECT_EQ(controller.mode_, OperatingMode::MPC_TROT);
    controller.estimate_.foot_vertical.height_m[0] = 0.;
    for (int i = 0; i < 12; ++i) Step();
    ASSERT_EQ(controller.mode_, OperatingMode::MPC_STANCE);
    ASSERT_EQ(controller.gait_transition_, Phase::NONE);
    ASSERT_TRUE(controller.stance_height_recovery_.active());
    auto& recovery = controller.stance_height_recovery_;
    for (int i = 0; i < 74; ++i) recovery.ObserveParkedTilt(true, .018, dt);
    EXPECT_FALSE(recovery.Advance(dt, .34, .08, .6)->anchor_confirmed_support);
    recovery.ObserveParkedTilt(true, .018, dt);  // 300 ms at 250 Hz
    ASSERT_TRUE(recovery.Advance(dt, .34, .08, .6)->anchor_confirmed_support);
  }

  void CheckAttitudeBrake() {
    RequestStart();
    policy.mode = kTrotFlRrMode;
    ++policy.sequence;
    Step();
    ASSERT_EQ(controller.mode_, OperatingMode::MPC_TROT);
    auto& guard = controller.attitude_guard_;
    for (int i = 0; i < 5; ++i) guard.Update(.26, 0., 0., true, false, dt);
    ASSERT_TRUE(guard.stopping());
    EXPECT_DOUBLE_EQ(controller.RecoveryBrakingRates().xy, 1.);
    EXPECT_DOUBLE_EQ(controller.RecoveryBrakingRates().yaw, 2.5);
    Step();  // Allow the slew to stop before asking for permanent stance.
    EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    command.vx = 0.;
    Step();
    ASSERT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
    FinishParking();
    command.vx = .1;
    for (int i = 0; i < 75; ++i) {
      guard.Update(0., 0., 0., false, false, dt);
      Step();
    }
    EXPECT_TRUE(guard.stopping());
    EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    for (int i = 0; i < 50; ++i) guard.Update(0., 0., 0., false, true, dt);
    EXPECT_FALSE(guard.active());
    RequestStart();
  }

  void CheckEarlyLanding(bool sag) {
    controller.posture_recovery_ = true;
    RequestStart();
    policy.mode = kTrotFrRlMode;
    policy.next_contact_mode = kTrotFlRrMode;
    ++policy.sequence;
    Step();
    ASSERT_EQ(controller.mode_, OperatingMode::MPC_TROT);
    policy.time_to_contact_change_s = .076;
    const auto& out = controller.stop_contact_transfer_.output();
    Apply(JoystickModeRequest::NONE);
    EXPECT_EQ(out.descent.mode, kStanceMode);
    controller.gait_condition_since_seconds_ = now - .125;
    Apply(JoystickModeRequest::NONE);
    EXPECT_EQ(out.descent.mode, kStanceMode);
    if (sag) {
      controller.motion_height_guard_.ObserveStance(.34, true, dt, .34);
      for (int i = 0; i < 24; ++i) controller.motion_height_guard_.Update(.30, true, dt);
      ASSERT_TRUE(controller.motion_height_guard_.active());
      ASSERT_FALSE(controller.motion_height_guard_.stopping());
      controller.last_submitted_velocity_ = {};
    } else {
      controller.gait_condition_since_seconds_ = now - .230;
    }
    Apply(JoystickModeRequest::NONE);
    Apply(JoystickModeRequest::NONE);
    EXPECT_GT(out.descent.depth_m, 0.);
    EXPECT_FALSE(out.active);
    EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    controller.gait_condition_since_seconds_ = -1.;
    Apply(JoystickModeRequest::NONE);
    EXPECT_GT(out.descent.depth_m, 0.);
    policy.mode = kTrotFlRrMode;
    policy.next_contact_mode = kTrotFrRlMode;
    Apply(JoystickModeRequest::NONE);
    EXPECT_EQ(out.descent.depth_m, 0.);
    EXPECT_EQ(out.descent.mode, kStanceMode);
  }

  void BeginParkingSteps() {
    controller.park_in_place_ = controller.posture_recovery_ = true;
    controller.TransitionTo(OperatingMode::MPC_TROT, now);
    controller.trot_enabled_ = true;
    controller.estimate_.angular_velocity_world.setZero();
    controller.estimate_.euler_zyx.setZero();
    policy.mode = kTrotFrRlMode;
    policy.next_contact_mode = kTrotFlRrMode;
    controller.last_wbc_trot_diagonal_ = policy.mode;
    controller.last_submitted_velocity_.vx = .04;
    Step();
    EXPECT_FALSE(controller.parking_steps_.active());
    controller.last_submitted_velocity_ = {};
    Step();
    ASSERT_TRUE(controller.parking_steps_.active());
    EXPECT_EQ(controller.parking_steps_.count(), 0u);
  }

  void CheckParkingSteps(bool cancel) {
    BeginParkingSteps();
    for (int i = 0; i < 45; ++i) Step();
    policy.mode = kStanceMode;  // overlap is not a new swing
    Step();
    EXPECT_EQ(controller.parking_steps_.count(), 0u);
    policy.mode = kTrotFlRrMode;
    policy.next_contact_mode = kTrotFrRlMode;
    ++policy.sequence;
    for (int i = 0; i < 55; ++i) Step();
    ASSERT_EQ(controller.gait_transition_, Phase::NONE);  // dwell has elapsed
    EXPECT_EQ(controller.parking_steps_.count(), 1u);
    Apply(JoystickModeRequest::NONE);
    EXPECT_TRUE(controller.stop_contact_transfer_.output().descent.nominal_step);
    if (cancel) {
      command.active = true;
      command.vy = -.16;
      Step();
      EXPECT_FALSE(controller.parking_steps_.active());
      EXPECT_EQ(controller.gait_condition_since_seconds_, -1.);
      EXPECT_EQ(controller.gait_transition_, Phase::NONE);
      return;
    }
    policy.mode = kTrotFrRlMode;
    policy.next_contact_mode = kTrotFlRrMode;
    ++policy.sequence;
    Step();
    EXPECT_EQ(controller.parking_steps_.count(), 2u);
    ASSERT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
    Apply(JoystickModeRequest::NONE);
    EXPECT_TRUE(controller.stop_contact_transfer_.output().descent.nominal_step);
    policy.mode = policy.next_contact_mode = kStanceMode;
    ++policy.sequence;
    auto& transfer = controller.stop_contact_transfer_;
    for (int i = 0; i < 20; ++i) Step();
    ASSERT_TRUE(transfer.output().active);
    ASSERT_EQ(controller.mode_, OperatingMode::MPC_TROT);
    for (int i = 0; i < 6 && transfer.output().active; ++i) {
      transfer.ObserveSolution(true, {37.,37.,37.,37.}, 148., dt);
      Step();
    }
    EXPECT_EQ(controller.mode_, OperatingMode::MPC_STANCE);
    EXPECT_FALSE(controller.parking_steps_.active());
  }

  void CheckParkingFallback(bool emergency) {
    BeginParkingSteps();
    if (emergency) {
      for (int i = 0; i < 6; ++i)
        controller.attitude_guard_.Update(.26, 0., 0., true, false, dt);
      Step();
    } else {
      // Wait for the full step-collection window even when a phase is missing.
      const double deadline = controller.gait_condition_since_seconds_ + 1.25 * kTrotPeriodSeconds;
      while (now + dt < deadline) Step();
      ASSERT_EQ(controller.gait_transition_, Phase::NONE);
      Step();
    }
    EXPECT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
    EXPECT_FALSE(controller.stop_contact_transfer_.output().complete);
    EXPECT_EQ(controller.mode_, OperatingMode::MPC_TROT);
    if (emergency) EXPECT_FALSE(controller.parking_steps_.active());
  }

  void CheckSupportVerification() {
    controller.posture_recovery_ = true;
    RequestStart();
    policy.mode = kTrotFlRrMode;
    ++policy.sequence;
    Step();
    command = {};
    joy.requested_mode = JoystickModeRequest::STANCE;
    for (int i = 0; i < 78; ++i) Step();
    policy.mode = policy.next_contact_mode = kStanceMode;
    ++policy.sequence;
    auto& transfer = controller.stop_contact_transfer_;
    for (int i = 0; i < 50; ++i) {
      Step();
      transfer.ObserveSolution(true, {0., 42., 44., 0.}, 148., dt);
    }
    EXPECT_EQ(transfer.output().contactMode(), kStanceMode);
    EXPECT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
    EXPECT_FALSE(controller.stance_height_recovery_.active());
    EXPECT_TRUE(transfer.output().redistribute);
    // Losing attitude on the exact confirmation tick must revoke the
    // previous three solves. Translation need not be fully quiet yet.
    for (int axis : {1, 2, 3}) {
      for (int i = 0; i < 3; ++i) {
        Step();
        transfer.ObserveSolution(true, {20., 20., 54., 54.}, 148., dt);
      }
      if (axis == 3) controller.estimate_.angular_velocity_world.x() = .36;
      else controller.estimate_.euler_zyx[axis] = -.26;
      Step();
      EXPECT_EQ(controller.gait_transition_, Phase::STOPPING_TROT);
      EXPECT_FALSE(transfer.output().attitude_ok);
      EXPECT_EQ(transfer.output().supported_s, 0.);
      controller.estimate_.euler_zyx.setZero();
      controller.estimate_.angular_velocity_world.setZero();
    }
    Step();
    for (int i = 0; i < 3; ++i) {
      EXPECT_EQ(controller.mode_, OperatingMode::MPC_TROT);
      transfer.ObserveSolution(true, {20., 20., 54., 54.}, 148., dt);
      Step();
    }
    EXPECT_EQ(controller.mode_, OperatingMode::MPC_STANCE);
    EXPECT_TRUE(controller.stance_height_recovery_.active());
    EXPECT_FALSE(transfer.output().active);
    RequestStart();
  }

  void CheckCancellation(bool late_policy) {
    RequestStart();
    policy.mode = kTrotFlRrMode;
    ++policy.sequence;
    Step();
    ASSERT_EQ(controller.mode_, OperatingMode::MPC_TROT);
    ASSERT_EQ(controller.gait_transition_, Phase::NONE);
    command = {};
    joy.requested_mode = JoystickModeRequest::STANCE;
    for (int i = 0; i < 78; ++i) Step();
    FinishParking();

    RequestStart();
    command = {};
    joy.requested_mode = JoystickModeRequest::STANCE;
    if (late_policy) {
      Step();  // Cancellation reached the supervisor while all four feet still supported.
      EXPECT_EQ(controller.mode_, OperatingMode::MPC_STANCE);
      EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    }
    ++policy.sequence;
    policy.mode = kTrotFlRrMode;
    Step();
    FinishParking();  // The old parking qualification cannot authorize this stop.
  }

  void CheckOldSequence() {
    RequestStart();
    policy.mode = kTrotFlRrMode;  // Same policy crossed a scheduled contact boundary.
    Step();
    FinishParking();
  }

  void CheckReleaseBeforeStart(bool reverse_instead) {
    RequestStart();
    // The ramp has not reached zero yet. The live input already has.
    controller.selected_velocity_intent_ = {};
    if (reverse_instead) {
      controller.selected_velocity_intent_.vx = -.08;
      controller.selected_velocity_intent_.active = true;
    }
    controller.limited_command_ = command;
    for (int i = 0; i < 60; ++i) {
      now += dt;
      joy.stamp_seconds = now;
      controller.UpdateLocomotionSupervisor(now, command, joy, policy, true, dt);
      EXPECT_EQ(controller.mode_, OperatingMode::MPC_STANCE);
      EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    }
    EXPECT_GT(controller.last_start_cancel_ros_s_, 0.);
    EXPECT_EQ(controller.limited_command_.vx, 0.);
    EXPECT_TRUE(controller.trot_enabled_);
    RequestStart();
    policy.mode = kTrotFrRlMode;
    ++policy.sequence;
    Step();
    EXPECT_EQ(controller.gait_transition_, Phase::NONE);
    EXPECT_EQ(controller.mode_, OperatingMode::MPC_TROT);
  }
};

TEST_F(ParkingTransitionTest, OnlyStraightReverseReleaseUsesDedicatedBrake) { CheckReverseRelease(); }
TEST_F(ParkingTransitionTest, MotorHeadroomIsSpecificToTrotThighs) { CheckTrotMotorBudget(); }
TEST(GaitRequests, MirrorRightSidestepOnceAndKeepTheRunningPhase) {
  EXPECT_EQ(TrotStartRequest({0., -.4}), GaitRequest::TrotFlRr);
  EXPECT_EQ(TrotStartRequest({0., .4}), GaitRequest::Trot);
  EXPECT_EQ(TrotStartRequest({-.4, -.1}), GaitRequest::Trot);
  EXPECT_EQ(TrotStartRequest({}), GaitRequest::Trot);
  EXPECT_TRUE(SameGaitRequest(GaitRequest::TrotFlRr, GaitRequest::Trot));
  EXPECT_FALSE(SameGaitRequest(GaitRequest::TrotFlRr, GaitRequest::CancelStart));
  EXPECT_FALSE(SameGaitRequest(GaitRequest::Stance, GaitRequest::TrotFlRr));
}
TEST_F(ParkingTransitionTest, SteppingDoesNotQualifyAsNeutral) { CheckStepDoesNotRearmReverse(); }
TEST_F(ParkingTransitionTest, SmallStickStepsUntilCentered) { CheckStepping(false); }
TEST_F(ParkingTransitionTest, StaleStickCannotKeepStepping) { CheckStepping(true); }
TEST_F(ParkingTransitionTest, TwoNewSwingsThenVerifiedTransfer) { CheckParkingSteps(false); }
TEST_F(ParkingTransitionTest, NewDemandCancelsCollection) { CheckParkingSteps(true); }
TEST_F(ParkingTransitionTest, HardBrakeDoesNotWaitForSwings) { CheckParkingFallback(true); }
TEST_F(ParkingTransitionTest, MissingPhaseOnlyRequestsVerifiedStop) { CheckParkingFallback(false); }
TEST_F(ParkingTransitionTest, LowStanceDelaysStartAndRevokesPendingRequest) { CheckStanceStart(); }
TEST_F(ParkingTransitionTest, RecoversOneRelaxedCalfBeforeFullStand) {
  CheckProneRecovery(JoystickModeRequest::STANCE, false);
}
TEST_F(ParkingTransitionTest, StuckCalfDoesNotStartStand) {
  CheckProneRecovery(JoystickModeRequest::STANCE, true);
}
TEST_F(ParkingTransitionTest, RecoveryRequiresHeldStand) {
  CheckProneRecovery(JoystickModeRequest::NONE, false);
}
TEST_F(ParkingTransitionTest, StaleStandCannotCompleteCalfRecovery) {
  CheckProneRecovery(JoystickModeRequest::STANCE, false, true);
}
TEST_F(ParkingTransitionTest, EstopOverridesCalfRecovery) {
  CheckProneRecovery(JoystickModeRequest::ESTOP, false);
}
TEST_F(ParkingTransitionTest, ManualReturnUsesStartSampleThenReleases) { CheckReturn(false, false); }
TEST_F(ParkingTransitionTest, EmergencyStopOverridesManualReturn) { CheckReturn(true, false); }
TEST_F(ParkingTransitionTest, StalledReturnFaultsAndRequiresNewCalibration) { CheckReturn(false, true); }
TEST_F(ParkingTransitionTest, ManualReturnParksBeforeFoldingAndCancelsOnStaleJoy) { CheckManualParking(); }

TEST(ProneReturn, ReservesLowerTravelWithoutChangingCalibrationOrRelease) {
  ProneReturn path;
  JointSample sample{};
  sample.valid.fill(1.);
  SafetyLimits limits;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const bool calf = i % kJointsPerLeg == 2;
    limits.lower_position[i] = calf ? -162. * kDegreesToRadians : -1.;
    limits.upper_position[i] = calf ? -.84 : 2.;
    sample.position[i] = kProneCalibrationPose[i % kJointsPerLeg];
  }
  sample.position[6] = .012;
  const auto calibrated = sample;
  path.Capture(sample, limits);
  ASSERT_TRUE(path.hasTarget());
  sample.position = kDefaultNominalJointPositions;
  HybridJointCommand command{};
  path.Begin(sample, command);
  int unloading = 0;
  auto state = ProneReturn::Result::Moving;
  for (int tick = 0; tick < 850; ++tick) {
    state = path.Advance(sample, .004, 2.5, 100., 2.2, command);
    if (state == ProneReturn::Result::Complete) break;
    ASSERT_EQ(state, ProneReturn::Result::Moving);
    sample.position = command.position;
    if (tick < 688) continue;
    for (std::size_t j = 0; j < kJointCount; ++j) {
      const double goal = j % kJointsPerLeg == 2 ? limits.lower_position[j] + .15
                                                 : calibrated.position[j];
      if (j % kJointsPerLeg == 2) {
        EXPECT_NEAR(command.position[j] / kDegreesToRadians, -153.405633, 1e-6);
      }
      EXPECT_NEAR(command.position[j], goal, 1e-12);
      EXPECT_NEAR(command.kp[j] / 100., command.kd[j] / 2.2, 1e-12);
    }
    if (command.kp[0] < 100.) ++unloading;
  }
  EXPECT_EQ(state, ProneReturn::Result::Complete);
  EXPECT_NEAR(unloading * .004, .25, .005);
  EXPECT_TRUE(path.NearTarget(calibrated));
  EXPECT_FALSE(path.NearTarget(sample));  // Restart exception still checks the original START.
}

TEST(ProneReturn, RelaxedSettlingIsCalfOnlyAndStillRequiresLowSpeed) {
  auto finish = [](std::size_t joint, double error, double speed) {
    ProneReturn path;
    SafetyLimits limits;
    limits.lower_position.fill(-3.);
    limits.upper_position.fill(3.);
    JointSample sample{};
    sample.valid.fill(1.);
    sample.position = kDefaultNominalJointPositions;
    path.Capture(sample, limits);
    HybridJointCommand command{};
    path.Begin(sample, command);
    sample.position[joint] -= error;
    sample.velocity[joint] = speed;
    auto result = ProneReturn::Result::Moving;
    for (int i = 0; i < 1000 && result == ProneReturn::Result::Moving; ++i) {
      result = path.Advance(sample, .004, 2.5, 100., 2.2, command);
    }
    return result;
  };
  for (std::size_t j = 0; j < kJointCount; ++j) {
    EXPECT_EQ(finish(j, .0795, .058), j % kJointsPerLeg == 2
        ? ProneReturn::Result::Complete : ProneReturn::Result::Blocked);
  }
  EXPECT_EQ(finish(11, .0899, 0.), ProneReturn::Result::Complete);
  EXPECT_EQ(finish(11, .0901, 0.), ProneReturn::Result::Blocked);
  EXPECT_EQ(finish(11, .0795, .351), ProneReturn::Result::Blocked);
}

TEST(ProneReturn, RequiresContinuousQuietSupportAndRejectsExpiredRequests) {
  EXPECT_TRUE(ProneReturn::Supporting({29., 30., 46., 47.}, 149.));
  EXPECT_FALSE(ProneReturn::Supporting({55., 0., 18., 18.}, 149.));
  EXPECT_FALSE(ProneReturn::Supporting({12., 12., 12., 12.}, 149.));
  ProneReturn path;
  path.Request(0.);
  EXPECT_FALSE(path.pending());
  JointSample sample;
  SafetyLimits limits;
  path.Capture(sample, limits);
  EXPECT_FALSE(path.hasTarget());
  sample.valid.fill(1.);
  path.Capture(sample, limits);
  path.Request(1.);
  for (int j = 0; j < 29; ++j) EXPECT_FALSE(path.Ready(true, .004));
  EXPECT_FALSE(path.Ready(false, .004));
  for (int j = 0; j < 29; ++j) EXPECT_FALSE(path.Ready(true, .004));
  EXPECT_TRUE(path.Ready(true, .004));
  path.Request(4.);
  EXPECT_TRUE(path.Expired(5.1));
  EXPECT_TRUE(path.Expired(.5));
}

TEST(ProneReturn, LegacyEmergencyStopWinsOverSimultaneousPassive) {
  std::array<double, 6> axes{};
  axes[2] = 1.;
  std::array<int, 8> buttons{};
  buttons[1] = buttons[3] = 1;
  EXPECT_EQ(MapJoystickInput(axes, buttons, {}, true, true, 1.).requested_mode,
            JoystickModeRequest::ESTOP);
}

TEST_F(ParkingTransitionTest, GeometricHandoffWaitsForLoadThenAllowsAnotherStart) {
  CheckSupportVerification();
}

TEST_F(ParkingTransitionTest, AttitudeBrakeWaitsForSupportBeforeRearmingHeldStick) {
  CheckAttitudeBrake();
}

TEST_F(ParkingTransitionTest, AnticipatesNeutralDwellOnlyOnLastSwing) {
  CheckEarlyLanding(false);
}
TEST_F(ParkingTransitionTest, PreparesLandingWhileSagRecoveryHasAlreadyBraked) {
  CheckEarlyLanding(true);
}

TEST_F(ParkingTransitionTest, ReleaseCancelsWhileRampStillRequestsMotion) {
  CheckReleaseBeforeStart(false);
}
TEST_F(ParkingTransitionTest, ReversalCannotConfirmTheOldRampedDirection) {
  CheckReleaseBeforeStart(true);
}

TEST(GaitTransitionTiming, CancelBeforeFirstLiftAndStopDuringOverlapUseDifferentEvents) {
  const std::vector<double> times{20.666, 20.806, 20.866, 21.006};
  const std::vector<std::size_t> modes{15, 9, 15, 6, 15};
  EXPECT_DOUBLE_EQ(GaitTransitionTime(GaitRequest::CancelStart, 0, times, modes, 20.50, 21.50), 20.666);
  EXPECT_DOUBLE_EQ(GaitTransitionTime(GaitRequest::Stance, 0, times, modes, 20.50, 21.50), 20.806);
  EXPECT_DOUBLE_EQ(GaitTransitionTime(GaitRequest::CancelStart, 1, times, modes, 20.69, 21.69), 20.806);
  EXPECT_DOUBLE_EQ(GaitTransitionTime(GaitRequest::Stance, 2, times, modes, 20.83, 21.83), 21.006);
  EXPECT_DOUBLE_EQ(GaitTransitionTime(GaitRequest::Trot, 2, times, modes, 20.83, 21.83), 20.866);
  EXPECT_DOUBLE_EQ(GaitTransitionTime(GaitRequest::CancelStart, 0, {}, {15}, 1., 2.), 1.05);
}

TEST_F(ParkingTransitionTest, CancellationCoincidesWithDiagonalPolicy) { CheckCancellation(false); }
TEST_F(ParkingTransitionTest, DiagonalPolicyArrivesAfterCancellation) { CheckCancellation(true); }
TEST_F(ParkingTransitionTest, OldSequenceDiagonalCannotConfirmARequestedStart) { CheckOldSequence(); }

}  // namespace custom_dog_control

namespace custom_dog_control {
TEST(AttitudeInnovationTest, StampCacheAndGyroPropagation) {
  AttitudeInnovation filter;
  ImuSample imu;
  imu.valid = true;
  imu.stamp_seconds = 10.;
  filter.Apply(imu, .4);
  imu.stamp_seconds += .005;
  imu.orientation_wxyz = {std::cos(.04),0.,0.,std::sin(.04)};
  auto first = filter.Apply(imu,.4);
  EXPECT_NEAR(first.orientation_wxyz[3],std::sin(.001),1e-8);
  EXPECT_GT(filter.residual_rad,.07);
  EXPECT_EQ(filter.Apply(imu,.4).orientation_wxyz,first.orientation_wxyz);
  imu.stamp_seconds += .1;
  EXPECT_NEAR(filter.Apply(imu,.4).orientation_wxyz[3],imu.orientation_wxyz[3],1e-9);
  imu.valid = false;
  EXPECT_FALSE(filter.Apply(imu,.4).valid);
  imu.valid = true;
  imu.orientation_wxyz = {1.,0.,0.,0.};
  imu.angular_velocity[2] = 4.;
  filter.Apply(imu,.4);
  imu.stamp_seconds += .005;
  imu.orientation_wxyz = {std::cos(.01),0.,0.,std::sin(.01)};
  EXPECT_NEAR(filter.Apply(imu,.4).orientation_wxyz[3],std::sin(.01),1e-9);
}
}
