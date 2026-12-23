#pragma once

namespace custom_dog_control::motor_io {
enum class Event {
  None, LateRecovered, RetryRecovered, NoResponse, PartialResponse, InvalidFrame,
  DeviceError, TransportError, Deadline, RetryFailed
};

inline const char* EventName(Event event) {
  switch (event) {
    case Event::None: return "none";
    case Event::LateRecovered: return "late_recovered";
    case Event::RetryRecovered: return "retry_recovered";
    case Event::NoResponse: return "no_response";
    case Event::PartialResponse: return "partial_response";
    case Event::InvalidFrame: return "invalid_frame";
    case Event::DeviceError: return "motor_error";
    case Event::TransportError: return "transport_error";
    case Event::Deadline: return "deadline_exceeded";
    case Event::RetryFailed: return "retry_no_response";
  }
  return "unknown";
}

struct Status {
  Event event = Event::None;
  int joint = -1;
  int motor_error = 0;
};
}  // namespace custom_dog_control::motor_io
