#pragma once
#include <cstdint>

namespace openarmx_hardware {
// This describes observed feedback, independently of requested enable state.
enum class MotorHealth : int { Unknown=0, Running=1, Disabled=2, Calibrating=3,
                              Fault=4, Stale=5, Absent=6 };
inline MotorHealth motor_health(bool present, uint64_t sequence, int pattern,
                               uint32_t fault, uint64_t age_ns) {
  if (!present) return MotorHealth::Absent;
  if (!sequence) return MotorHealth::Unknown;
  if (age_ns > 500000000ULL) return MotorHealth::Stale;
  if (fault) return MotorHealth::Fault;
  if (pattern == 2) return MotorHealth::Running;
  if (pattern == 0) return MotorHealth::Disabled;
  if (pattern == 1) return MotorHealth::Calibrating;
  return MotorHealth::Unknown;
}
inline bool motor_health_alarm(MotorHealth health, bool expected_active) {
  return health == MotorHealth::Fault || (expected_active &&
    health != MotorHealth::Running && health != MotorHealth::Absent);
}
inline const char * motor_health_name(MotorHealth health) {
  switch (health) {
    case MotorHealth::Running: return "RUNNING";
    case MotorHealth::Disabled: return "DISABLED/Reset";
    case MotorHealth::Calibrating: return "CALIBRATING";
    case MotorHealth::Fault: return "FAULT";
    case MotorHealth::Stale: return "FEEDBACK_TIMEOUT";
    case MotorHealth::Absent: return "NOT_CONFIGURED";
    default: return "UNKNOWN/NO_FEEDBACK";
  }
}
}  // namespace openarmx_hardware
