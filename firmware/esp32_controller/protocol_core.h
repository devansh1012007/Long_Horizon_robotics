// RecoverGraph ESP32 protocol core — shared host-independent validation.
// C++11, intentionally independent of Arduino and actuator libraries.
#ifndef RG_PROTOCOL_CORE_H
#define RG_PROTOCOL_CORE_H

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rg {

static const int kProtocolVersion = 1;
static const std::size_t kCommandIdMax = 63;
static const unsigned long kWatchdogTimeoutMs = 800;
static const std::size_t kCommandCacheSize = 32;

enum class DeviceState {
  IDLE,
  ACTIVE,
  WATCHDOG_HOLD,
  ESTOP_HOLD
};

enum class Rejection {
  None,
  MalformedMessage,
  InvalidProtocolVersion,
  DeviceIdMismatch,
  BootIdMismatch,
  StaleSequence,
  InvalidJointCount,
  NonFiniteValue,
  OutOfRange,
  VelocityLimit,
  ExpiredCommand,
  FaultStateActive,
  LocalResetRequired,
  UnknownDriver
};

inline const char* rejection_name(Rejection reason) {
  switch (reason) {
    case Rejection::MalformedMessage: return "malformed_message";
    case Rejection::InvalidProtocolVersion: return "invalid_protocol_version";
    case Rejection::DeviceIdMismatch: return "device_id_mismatch";
    case Rejection::BootIdMismatch: return "boot_id_mismatch";
    case Rejection::StaleSequence: return "stale_sequence";
    case Rejection::InvalidJointCount: return "invalid_joint_count";
    case Rejection::NonFiniteValue: return "non_finite_value";
    case Rejection::OutOfRange: return "out_of_range";
    case Rejection::VelocityLimit: return "velocity_limit";
    case Rejection::ExpiredCommand: return "expired_command";
    case Rejection::FaultStateActive: return "fault_state_active";
    case Rejection::LocalResetRequired: return "local_reset_required";
    case Rejection::UnknownDriver: return "unknown_driver";
    case Rejection::None: return "accepted";
  }
  return "unknown";
}

enum class CachedCommandResult {
  NOT_FOUND,
  REPLAY_ACCEPTED,
  REPLAY_REJECTED,
  COMMAND_ID_CONFLICT
};

struct JointLimits {
  int joint_count;
  const char* device_id;
  const char* boot_id;
  const float* lower;
  const float* upper;
  const float* max_velocity;
  bool output_enabled;
  bool estop_input_available;
  bool local_reset_input_available;
};

struct Command {
  int version;
  const char* type;
  const char* device_id;
  const char* boot_id;
  const char* command_id;
  unsigned long sequence;
  unsigned long command_age_ms;
  unsigned long valid_for_ms;
  unsigned long duration_ms;
  const float* positions;
  int position_count;
  const float* current_positions;
  std::uint64_t fingerprint;
  const char* stop_mode;
};

class ProtocolCore {
 public:
  explicit ProtocolCore(const JointLimits& limits)
      : limits_(limits),
        state_(DeviceState::IDLE),
        last_sequence_(0),
        last_heartbeat_ms_(0),
        heartbeat_seen_(false),
        watchdog_expired_(false),
        emergency_stop_asserted_(false),
        local_reset_authorized_(false),
        cache_next_(0) {
    for (std::size_t i = 0; i < kCommandCacheSize; ++i) {
      cache_[i].command_id[0] = '\0';
      cache_[i].fingerprint = 0;
      cache_[i].accepted = false;
      cache_[i].rejection = Rejection::None;
    }
  }

  DeviceState state() const { return state_; }
  unsigned long last_sequence() const { return last_sequence_; }
  bool fault_active() const {
    return state_ == DeviceState::WATCHDOG_HOLD ||
           state_ == DeviceState::ESTOP_HOLD;
  }
  bool emergency_stop_asserted() const {
    return emergency_stop_asserted_;
  }
  bool watchdog_expired() const { return watchdog_expired_; }

  Rejection validate(const Command& command) const {
    if (command.version != kProtocolVersion) {
      return Rejection::InvalidProtocolVersion;
    }
    if (command.type == nullptr || command.device_id == nullptr ||
        command.boot_id == nullptr || command.command_id == nullptr) {
      return Rejection::MalformedMessage;
    }
    if (limits_.device_id == nullptr ||
        std::strcmp(command.device_id, limits_.device_id) != 0) {
      return Rejection::DeviceIdMismatch;
    }
    const bool is_hello = std::strcmp(command.type, "hello") == 0;
    if (!is_hello &&
        (limits_.boot_id == nullptr ||
         std::strcmp(command.boot_id, limits_.boot_id) != 0)) {
      return Rejection::BootIdMismatch;
    }
    if (is_hello && command.boot_id[0] != '\0' &&
        (limits_.boot_id == nullptr ||
         std::strcmp(command.boot_id, limits_.boot_id) != 0)) {
      return Rejection::BootIdMismatch;
    }
    if (command.sequence <= last_sequence_) {
      return Rejection::StaleSequence;
    }

    const bool mutating = is_mutating_type(command.type);
    if (mutating && command.command_id[0] == '\0') {
      return Rejection::MalformedMessage;
    }

    const bool is_stop = std::strcmp(command.type, "stop") == 0;
    const bool is_reset = std::strcmp(command.type, "reset_fault") == 0;
    const bool is_heartbeat = std::strcmp(command.type, "heartbeat") == 0;
    if (fault_active() || emergency_stop_asserted_) {
      if (!is_stop && !is_reset && !is_heartbeat && !is_hello) {
        return Rejection::FaultStateActive;
      }
    }

    if (is_reset && fault_active()) {
      if (emergency_stop_asserted_) {
        return Rejection::FaultStateActive;
      }
      if (!local_reset_authorized_) {
        return Rejection::LocalResetRequired;
      }
    }

    if (std::strcmp(command.type, "trajectory_segment") == 0) {
      if (command.position_count != limits_.joint_count ||
          command.positions == nullptr ||
          command.current_positions == nullptr ||
          limits_.joint_count <= 0) {
        return Rejection::InvalidJointCount;
      }
      if (command.duration_ms == 0 || command.valid_for_ms == 0 ||
          command.command_age_ms > command.valid_for_ms) {
        return Rejection::ExpiredCommand;
      }
      for (int i = 0; i < limits_.joint_count; ++i) {
        const float target = command.positions[i];
        const float current = command.current_positions[i];
        if (!std::isfinite(target) || !std::isfinite(current)) {
          return Rejection::NonFiniteValue;
        }
        if (limits_.lower == nullptr || limits_.upper == nullptr ||
            target < limits_.lower[i] || target > limits_.upper[i]) {
          return Rejection::OutOfRange;
        }
        if (limits_.max_velocity != nullptr) {
          const float seconds =
              static_cast<float>(command.duration_ms) / 1000.0f;
          const float velocity = std::fabs(target - current) / seconds;
          if (!std::isfinite(velocity) ||
              velocity > limits_.max_velocity[i]) {
            return Rejection::VelocityLimit;
          }
        }
      }
      if (!limits_.output_enabled) {
        return Rejection::UnknownDriver;
      }
      return Rejection::None;
    }

    if (std::strcmp(command.type, "hello") == 0 ||
        std::strcmp(command.type, "heartbeat") == 0 ||
        is_stop || is_reset) {
      return Rejection::None;
    }
    return Rejection::UnknownDriver;
  }

  void accept(const Command& command, unsigned long now_ms) {
    if (command.sequence > last_sequence_) {
      last_sequence_ = command.sequence;
    }
    if (command.type == nullptr) return;

    if (std::strcmp(command.type, "heartbeat") == 0) {
      last_heartbeat_ms_ = now_ms;
      heartbeat_seen_ = true;
      watchdog_expired_ = false;
      // A heartbeat never clears a latched safe state.
      return;
    }
    if (std::strcmp(command.type, "hello") == 0) {
      return;
    }
    if (std::strcmp(command.type, "reset_fault") == 0) {
      reset_fault();
      last_heartbeat_ms_ = now_ms;
      heartbeat_seen_ = true;
      return;
    }
    if (std::strcmp(command.type, "stop") == 0) {
      if (!emergency_stop_asserted_ && !watchdog_expired_) {
        state_ = DeviceState::IDLE;
      }
      return;
    }
    if (std::strcmp(command.type, "trajectory_segment") == 0) {
      state_ = DeviceState::ACTIVE;
    }
  }

  void on_motion_completed() {
    if (state_ == DeviceState::ACTIVE) state_ = DeviceState::IDLE;
  }

  void on_motion_stopped() {
    if (state_ == DeviceState::ACTIVE) state_ = DeviceState::IDLE;
  }

  void on_watchdog_expired() {
    watchdog_expired_ = true;
    state_ = DeviceState::WATCHDOG_HOLD;
  }

  bool watchdog_tick(unsigned long now_ms) {
    if (!heartbeat_seen_ || watchdog_expired_) return false;
    if (static_cast<unsigned long>(now_ms - last_heartbeat_ms_) <
        kWatchdogTimeoutMs) {
      return false;
    }
    on_watchdog_expired();
    return true;
  }

  void on_emergency_stop() {
    emergency_stop_asserted_ = true;
    local_reset_authorized_ = false;
    state_ = DeviceState::ESTOP_HOLD;
  }

  void on_emergency_stop_released() {
    emergency_stop_asserted_ = false;
    // The ESTOP_HOLD state remains latched until local reset authorization.
  }

  void authorize_local_reset() {
    if (!emergency_stop_asserted_ && fault_active()) {
      local_reset_authorized_ = true;
    }
  }

  bool reset_fault() {
    if (emergency_stop_asserted_ || !local_reset_authorized_) return false;
    state_ = DeviceState::IDLE;
    watchdog_expired_ = false;
    local_reset_authorized_ = false;
    return true;
  }

  void remember_command(const char* command_id,
                        std::uint64_t fingerprint,
                        bool accepted,
                        Rejection rejection) {
    if (command_id == nullptr || command_id[0] == '\0') return;
    CacheEntry& entry = cache_[cache_next_];
    std::strncpy(entry.command_id, command_id, kCommandIdMax);
    entry.command_id[kCommandIdMax] = '\0';
    entry.fingerprint = fingerprint;
    entry.accepted = accepted;
    entry.rejection = rejection;
    cache_next_ = (cache_next_ + 1) % kCommandCacheSize;
  }

  CachedCommandResult lookup_command(const char* command_id,
                                     std::uint64_t fingerprint) const {
    if (command_id == nullptr || command_id[0] == '\0') {
      return CachedCommandResult::NOT_FOUND;
    }
    for (std::size_t i = 0; i < kCommandCacheSize; ++i) {
      const CacheEntry& entry = cache_[i];
      if (entry.command_id[0] == '\0' ||
          std::strcmp(entry.command_id, command_id) != 0) {
        continue;
      }
      if (entry.fingerprint != fingerprint) {
        return CachedCommandResult::COMMAND_ID_CONFLICT;
      }
      return entry.accepted
          ? CachedCommandResult::REPLAY_ACCEPTED
          : CachedCommandResult::REPLAY_REJECTED;
    }
    return CachedCommandResult::NOT_FOUND;
  }

 private:
  struct CacheEntry {
    char command_id[kCommandIdMax + 1];
    std::uint64_t fingerprint;
    bool accepted;
    Rejection rejection;
  };

  static bool is_mutating_type(const char* type) {
    return std::strcmp(type, "trajectory_segment") == 0 ||
           std::strcmp(type, "gripper") == 0 ||
           std::strcmp(type, "stop") == 0 ||
           std::strcmp(type, "reset_fault") == 0;
  }

  JointLimits limits_;
  DeviceState state_;
  unsigned long last_sequence_;
  unsigned long last_heartbeat_ms_;
  bool heartbeat_seen_;
  bool watchdog_expired_;
  bool emergency_stop_asserted_;
  bool local_reset_authorized_;
  CacheEntry cache_[kCommandCacheSize];
  std::size_t cache_next_;
};

}  // namespace rg

#endif  // RG_PROTOCOL_CORE_H
