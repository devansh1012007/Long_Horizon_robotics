// protocol_core.h — ESP32 device-side protocol state machine (§6.3).
//
// Reference skeleton, dependency-free: compile with any C++11 toolchain
// (g++ conformance tests) or include from the sketch. The host-side twin
// lives at recovergraph/rg_robot/adapters/esp32/protocol.py; the
// rejection reasons and envelope semantics MUST stay identical — change
// them in both places or not at all.
//
// Angles are radians, distances metres, durations milliseconds.
#ifndef RG_PROTOCOL_CORE_H
#define RG_PROTOCOL_CORE_H

#include <cmath>

namespace rg {

constexpr int kProtocolVersion = 1;
constexpr unsigned long kWatchdogTimeoutMs = 800;   // §6.3/§6.4

enum class DeviceState { IDLE, ACTIVE, WATCHDOG_HOLD, ESTOP_HOLD };

enum class Rejection : int {
  None = 0,
  MalformedMessage,
  InvalidProtocolVersion,
  DeviceIdMismatch,
  BootIdMismatch,
  StaleSequence,
  InvalidJointCount,
  NonFiniteValue,
  OutOfRange,
  ExpiredCommand,
  UnknownDriver,
  FaultStateActive,
};

inline const char* rejection_name(Rejection r) {
  switch (r) {
    case Rejection::MalformedMessage:     return "malformed_message";
    case Rejection::InvalidProtocolVersion: return "invalid_protocol_version";
    case Rejection::DeviceIdMismatch:     return "device_id_mismatch";
    case Rejection::BootIdMismatch:       return "boot_id_mismatch";
    case Rejection::StaleSequence:        return "stale_sequence";
    case Rejection::InvalidJointCount:    return "invalid_joint_count";
    case Rejection::NonFiniteValue:      return "non_finite_value";
    case Rejection::OutOfRange:           return "out_of_range";
    case Rejection::ExpiredCommand:       return "expired_command";
    case Rejection::UnknownDriver:        return "unknown_driver";
    case Rejection::FaultStateActive:     return "fault_state_active";
    case Rejection::None:                 return "accepted";
  }
  return "unknown";
}

// Device-side joint limits (radians). Populated from the generated robot
// configuration; the host validates first, the device enforces anyway.
struct JointLimits {
  int joint_count;
  const float* lower;
  const float* upper;
};

// One parsed trajectory-segment command (sketch fills this from JSON).
struct Command {
  int version;
  unsigned long sequence;
  unsigned long command_age_ms;   // now - timestamp, computed by the sketch
  unsigned long valid_for_ms;
  unsigned long duration_ms;
  const float* positions;          // joint_count entries, radians
};

class ProtocolCore {
 public:
  explicit ProtocolCore(const JointLimits& limits)
      : limits_(limits), state_(DeviceState::IDLE),
        last_sequence_(0), watchdog_expired_(false) {}

  DeviceState state() const { return state_; }
  bool fault_active() const {
    return state_ == DeviceState::WATCHDOG_HOLD ||
           state_ == DeviceState::ESTOP_HOLD;
  }
  unsigned long last_sequence() const { return last_sequence_; }

  // §6.3: validate one trajectory_segment against the device rules.
  Rejection validate(const Command& cmd) const {
    if (cmd.version != kProtocolVersion)
      return Rejection::InvalidProtocolVersion;
    if (fault_active())
      return Rejection::FaultStateActive;
    if (cmd.sequence <= last_sequence_)
      return Rejection::StaleSequence;              // duplicates + stale
    if (cmd.positions == nullptr)
      return Rejection::InvalidJointCount;
    for (int i = 0; i < limits_.joint_count; ++i) {
      if (!std::isfinite(cmd.positions[i]))
        return Rejection::NonFiniteValue;           // NaN/Inf never move a joint
      if (cmd.positions[i] < limits_.lower[i] ||
          cmd.positions[i] > limits_.upper[i])
        return Rejection::OutOfRange;               // defence in depth
    }
    if (cmd.valid_for_ms == 0 ||
        cmd.command_age_ms > cmd.valid_for_ms)
      return Rejection::ExpiredCommand;
    return Rejection::None;
  }

  // Accept a validated command: advance the sequence and enter ACTIVE.
  void accept(const Command& cmd) {
    last_sequence_ = cmd.sequence;
    state_ = DeviceState::ACTIVE;
    watchdog_expired_ = false;
    // The sketch drives the actuators over duration_ms here
    // (Milestone 2: PWM/servo output, non-blocking millis() loop).
  }

  // §6.4: heartbeat starvation — hold position, stop accepting motion.
  void on_watchdog_expired() {
    state_ = DeviceState::WATCHDOG_HOLD;
    watchdog_expired_ = true;
    // The configured safe state for this reference arm is HOLD (torque
    // stays active); validate per mechanism before changing.
  }

  void on_emergency_stop() {         // §6.5: hardware input, always wins
    state_ = DeviceState::ESTOP_HOLD;
  }

  // §6.5: reset_fault after a LOCAL reset + operator acknowledgement.
  bool reset_fault() {
    if (state_ == DeviceState::ESTOP_HOLD) {
      return false;                  // e-stop requires the local hardware path
    }
    state_ = DeviceState::IDLE;
    watchdog_expired_ = false;
    return true;
  }

  bool watchdog_expired() const { return watchdog_expired_; }

 private:
  JointLimits limits_;
  DeviceState state_;
  unsigned long last_sequence_;
  bool watchdog_expired_;
};

}  // namespace rg

#endif  // RG_PROTOCOL_CORE_H
