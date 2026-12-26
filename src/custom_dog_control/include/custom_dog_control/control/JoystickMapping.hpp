#pragma once

#include "custom_dog_control/control/ControlTypes.hpp"

namespace custom_dog_control {

enum class JoystickModeRequest : std::uint8_t {
  NONE,
  PASSIVE,
  CALIBRATE,
  STANCE,
  TROT,
  ESTOP,
};

struct JoystickInput {
  VelocityCommand velocity;
  JoystickModeRequest requested_mode = JoystickModeRequest::NONE;
  double stamp_seconds = 0.0;
  double source_stamp_seconds = 0.0;
  bool active = false;
  // A deflected stick below the travel threshold requests a zero-speed gait.
  bool step_in_place = false;
  // Keep the physical START state even when an LT combination takes priority.
  bool calibration_button_valid = false;
  bool calibration_pressed = false;
};

// Map the usable part of the stick continuously from zero to full speed.
inline double LegacyJoystickAxis(double value) {
  constexpr double deadband = 0.08;
  if (!std::isfinite(value)) return 0.0;
  const double magnitude = std::min(std::abs(value), 1.0);
  if (magnitude <= deadband) return 0.0;
  return std::copysign((magnitude - deadband) / (1.0 - deadband), value);
}

// Decode a complete input snapshot only. Calibration readiness and mode
// admission remain in the control thread's state machine, never in callbacks.
// Container arguments accept sensor_msgs::Joy arrays or synthetic test inputs.
template <typename Axes, typename Buttons>
JoystickInput MapJoystickInput(
    const Axes& axes, const Buttons& buttons, const VelocityLimits& limits,
    bool legacy_layout, bool legacy_y_right, double stamp_seconds, double forward_min = 0.0,
    double reverse_min = 0.0, double lateral_min = 0.0) {
  JoystickInput input;
  input.stamp_seconds = stamp_seconds;
  input.velocity.stamp_seconds = stamp_seconds;
  const auto axis = [&](std::size_t index) -> double {
    return index < axes.size() ? axes[index] : 0.0;
  };
  const auto button = [&](std::size_t index) {
    return index < buttons.size() && buttons[index] != 0;
  };
  const auto longitudinal_velocity = [&](double direction) {
    return std::clamp(direction, -1., 1.) * (direction < 0. ? limits.reverseSpeedLimit() : limits.vx);
  };

  if (legacy_layout) {
    // The legacy event2joy layout contains six axes and at least eight buttons.
    // Reject incomplete frames instead of interpreting a missing trigger.
    if (axes.size() < 6 || buttons.size() < 8) return input;
    input.calibration_button_valid = true;
    input.calibration_pressed = button(7);
    // event2joy reports up/left as negative. The left stick translates
    // and right-stick horizontal turns, with REP-103 positive left/CCW.
    input.velocity.vx = longitudinal_velocity(-LegacyJoystickAxis(axis(1)));
    input.velocity.vy = -LegacyJoystickAxis(axis(0)) * limits.vy;
    input.velocity.yaw = -LegacyJoystickAxis(axis(3)) * limits.yaw;
    const bool trigger_pressed = axis(2) > 0.0;
    if (trigger_pressed && button(3)) {
      // Emergency stop wins even while the return-to-prone button is held.
      input.requested_mode = JoystickModeRequest::ESTOP;
    } else if (trigger_pressed && button(1)) {
      input.requested_mode = JoystickModeRequest::PASSIVE;
    } else if (trigger_pressed && button(0)) {
      input.requested_mode = JoystickModeRequest::STANCE;
    } else if (trigger_pressed && button(2)) {
      input.requested_mode = JoystickModeRequest::TROT;
    } else if (button(7)) {
      input.requested_mode = JoystickModeRequest::CALIBRATE;
    }
  } else {
    // Simulation, keyboard and standard Joy layout use a positive forward axis.
    input.calibration_button_valid = buttons.size() > 7;
    input.calibration_pressed = button(7);
    // Keep unfiltered standard Joy inputs for profiles without travel thresholds.
    // With thresholds, filter all three axes so stick noise cannot cancel an in-place step.
    const bool use_deadband = forward_min > 0. || reverse_min > 0. || lateral_min > 0.;
    const auto stick = [&](std::size_t index) {
      return use_deadband ? LegacyJoystickAxis(axis(index)) : axis(index);
    };
    input.velocity.vx = longitudinal_velocity(stick(1));
    input.velocity.vy = LegacyJoyLateralToRep103(stick(0) * limits.vy, legacy_y_right);
    input.velocity.yaw = stick(3) * limits.yaw;
    if (button(3)) {
      input.requested_mode = JoystickModeRequest::ESTOP;
    } else if (button(1)) {
      input.requested_mode = JoystickModeRequest::PASSIVE;
    } else if (button(7)) {
      input.requested_mode = JoystickModeRequest::CALIBRATE;
    } else if (button(2)) {
      input.requested_mode = JoystickModeRequest::TROT;
    } else if (button(0)) {
      input.requested_mode = JoystickModeRequest::STANCE;
    }
  }
  // Threshold the unslewed request per axis. A ramp, braking command or
  // supervised limit may legitimately pass through smaller speeds.
  const auto gate = [](double& v, double minimum) {
    if (v == 0. || std::abs(v) >= minimum) return false;
    // Joy axes are float32. Accept a rounded representation of the boundary.
    if (minimum - std::abs(v) <= 1e-7) {
      v = std::copysign(minimum, v);
      return false;
    }
    v = 0.;
    return true;
  };
  const bool small_x = gate(input.velocity.vx, input.velocity.vx < 0. ? reverse_min : forward_min);
  const bool small_y = gate(input.velocity.vy, lateral_min);
  input.step_in_place = (small_x || small_y) && input.velocity.vx == 0. &&
      input.velocity.vy == 0. && input.velocity.yaw == 0.;
  input.velocity.active = true;
  const double magnitude = std::max({std::abs(input.velocity.vx),
                                    std::abs(input.velocity.vy),
                                    std::abs(input.velocity.yaw)});
  // A mode button with centered sticks does not override a fresh /cmd_vel.
  input.active = input.step_in_place || (legacy_layout ? magnitude > 0.0 : magnitude > 0.01);
  return input;
}

// Preserve command-source priority and remember which ramp to apply if both
// sources are unavailable.
class VelocityCommandSelector {
 public:
  void Reset() { last_source_was_joystick_ = step_in_place_ = false; }
  bool step_in_place() const { return step_in_place_; }
  bool last_source_was_joystick() const { return last_source_was_joystick_; }

  VelocityCommand Select(
      const JoystickInput& joy, const VelocityCommand& cmd_vel,
      double now_seconds, double joy_timeout_s, double command_timeout_s) {
    const auto fresh = [now_seconds](double stamp, double timeout) {
      const double age = now_seconds - stamp;
      return std::isfinite(age) && age >= 0.0 && age <= timeout;
    };
    step_in_place_ = false;
    if (joy.velocity.active && joy.active && fresh(joy.stamp_seconds, joy_timeout_s)) {
      last_source_was_joystick_ = true;
      step_in_place_ = joy.step_in_place;
      return joy.velocity;
    }
    if (cmd_vel.active && fresh(cmd_vel.stamp_seconds, command_timeout_s)) {
      last_source_was_joystick_ = false;
      return cmd_vel;
    }
    // On input timeout, retain the previous source's deceleration rate.
    return {};
  }

 private:
  bool last_source_was_joystick_ = false;
  bool step_in_place_ = false;
};

// The positive floor only relaxes the tracking cap up to the requested
// speed. It must never raise a reduced request from a motion guard.
inline double LimitAcceleratingReference(double requested, double measured, double max_lead,
                                         double forward_min = 0.0) {
  if (requested > 0.0) {
    return std::min(requested, std::max(forward_min, std::max(0.0, measured) + max_lead));
  }
  if (requested < 0.0) {
    return std::max(requested, std::min(0.0, measured) - max_lead);
  }
  return 0.0;
}

inline double SlewJoystickAxis(double current, double target, double submitted,
                               double acceleration, double deceleration, double dt,
                               std::optional<double> reverse_acceleration = std::nullopt,
                               double forward_min = 0.0, double reverse_min = 0.0) {
  const auto ramp = [&](double from, double elapsed) {
    if (forward_min > 0.0 && target > 0.0 && acceleration > 0.0 && elapsed > 0.0) {
      if (from < 0.0) return Slew(from, 0.0, acceleration, elapsed);
      if (from < std::min(target, forward_min)) return std::min(target, forward_min);
    }
    if (reverse_min > 0. && target < 0. && elapsed > 0.) {
      if (from > 0.) return Slew(from, 0., acceleration, elapsed);
      if (from > std::max(target, -reverse_min)) return std::max(target, -reverse_min);
    }
    return SlewLongitudinalVelocity(from, target, acceleration,
        reverse_acceleration.value_or(acceleration), elapsed);
  };
  if (deceleration == 0.0 || (target - current) * current >= 0.0) {
    return ramp(current, dt);
  }
  // Discard motion that has accumulated upstream of the reference submitted
  // to NMPC. Preserve progress if the submitted target is held between updates.
  const double start = std::clamp(submitted, std::min(0.0, current), std::max(0.0, current));
  if (target * start < 0.0) {
    const double stop_time = std::abs(start) / deceleration;
    if (dt <= stop_time || (target > 0. ? forward_min : reverse_min) > 0.)
      return Slew(start, 0.0, deceleration, dt);
    return ramp(0.0, dt - stop_time);
  }
  const bool braking = std::abs(target) < std::abs(start);
  return braking ? Slew(start, target, deceleration, dt) : ramp(start, dt);
}

}  // namespace custom_dog_control
