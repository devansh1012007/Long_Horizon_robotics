#include "protocol_core.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>

namespace {

const float kLower[2] = {-1.0f, -1.0f};
const float kUpper[2] = {1.0f, 1.0f};
const float kVelocity[2] = {2.0f, 2.0f};
const char kDeviceId[] = "arm-001";
const char kBootId[] = "boot-test";

rg::JointLimits make_limits() {
  rg::JointLimits limits = {
      2, kDeviceId, kBootId, kLower, kUpper, kVelocity, true, true, true};
  return limits;
}

rg::Command make_segment(unsigned long sequence,
                         const float* target,
                         const float* current,
                         const char* command_id = "cmd-1",
                         unsigned long duration_ms = 1000) {
  rg::Command command = {};
  command.version = rg::kProtocolVersion;
  command.type = "trajectory_segment";
  command.device_id = kDeviceId;
  command.boot_id = kBootId;
  command.command_id = command_id;
  command.sequence = sequence;
  command.command_age_ms = 10;
  command.valid_for_ms = 400;
  command.duration_ms = duration_ms;
  command.positions = target;
  command.position_count = 2;
  command.current_positions = current;
  command.fingerprint = 0x1234;
  command.stop_mode = "hold";
  return command;
}

void test_accepts_bounded_motion_and_advances_sequence() {
  const float current[2] = {0.0f, 0.0f};
  const float target[2] = {0.2f, -0.3f};
  rg::ProtocolCore core(make_limits());
  rg::Command command = make_segment(1, target, current);
  assert(core.validate(command) == rg::Rejection::None);
  core.accept(command, 100);
  assert(core.last_sequence() == 1);
  assert(core.state() == rg::DeviceState::ACTIVE);
  core.on_motion_completed();
  assert(core.state() == rg::DeviceState::IDLE);
}

void test_rejects_invalid_protocol_identity_sequence_and_command_id() {
  const float current[2] = {0.0f, 0.0f};
  const float target[2] = {0.2f, -0.3f};
  rg::ProtocolCore core(make_limits());

  rg::Command command = make_segment(1, target, current);
  command.version = 99;
  assert(core.validate(command) == rg::Rejection::InvalidProtocolVersion);

  command.version = rg::kProtocolVersion;
  command.device_id = "wrong-device";
  assert(core.validate(command) == rg::Rejection::DeviceIdMismatch);

  command.device_id = kDeviceId;
  command.boot_id = "old-boot";
  assert(core.validate(command) == rg::Rejection::BootIdMismatch);

  command.boot_id = kBootId;
  command.command_id = "";
  assert(core.validate(command) == rg::Rejection::MalformedMessage);

  command.command_id = "cmd-1";
  core.accept(command, 100);
  assert(core.validate(command) == rg::Rejection::StaleSequence);
}

void test_rejects_joint_count_non_finite_and_position_limits() {
  const float current[2] = {0.0f, 0.0f};
  rg::ProtocolCore core(make_limits());

  const float target[2] = {0.2f, -0.3f};
  rg::Command command = make_segment(1, target, current);
  command.position_count = 1;
  assert(core.validate(command) == rg::Rejection::InvalidJointCount);

  const float nan_target[2] = {NAN, 0.0f};
  command = make_segment(1, nan_target, current);
  assert(core.validate(command) == rg::Rejection::NonFiniteValue);

  const float out_of_range[2] = {1.01f, 0.0f};
  command = make_segment(1, out_of_range, current);
  assert(core.validate(command) == rg::Rejection::OutOfRange);
}

void test_rejects_expired_and_over_velocity_commands() {
  const float current[2] = {0.0f, 0.0f};
  const float target[2] = {0.9f, 0.0f};
  rg::ProtocolCore core(make_limits());

  rg::Command command = make_segment(1, target, current, "cmd-1", 100);
  assert(core.validate(command) == rg::Rejection::VelocityLimit);

  command = make_segment(1, target, current, "cmd-1", 1000);
  command.command_age_ms = 401;
  assert(core.validate(command) == rg::Rejection::ExpiredCommand);

  command.command_age_ms = 10;
  command.valid_for_ms = 0;
  assert(core.validate(command) == rg::Rejection::ExpiredCommand);
}

void test_idempotency_cache_replay_and_conflict() {
  rg::ProtocolCore core(make_limits());
  core.remember_command("cmd-id", 0xAA, true, rg::Rejection::None);
  assert(core.lookup_command("cmd-id", 0xAA) ==
         rg::CachedCommandResult::REPLAY_ACCEPTED);
  assert(core.lookup_command("cmd-id", 0xBB) ==
         rg::CachedCommandResult::COMMAND_ID_CONFLICT);
  core.remember_command("cmd-failed", 0xCC, false,
                        rg::Rejection::OutOfRange);
  assert(core.lookup_command("cmd-failed", 0xCC) ==
         rg::CachedCommandResult::REPLAY_REJECTED);
  assert(core.lookup_command("missing", 0) ==
         rg::CachedCommandResult::NOT_FOUND);
}

void test_watchdog_latches_until_local_reset() {
  rg::ProtocolCore core(make_limits());
  rg::Command heartbeat = {};
  heartbeat.version = rg::kProtocolVersion;
  heartbeat.type = "heartbeat";
  heartbeat.device_id = kDeviceId;
  heartbeat.boot_id = kBootId;
  heartbeat.command_id = "";
  heartbeat.sequence = 1;
  core.accept(heartbeat, 100);

  assert(!core.watchdog_tick(899));
  assert(core.watchdog_tick(900));
  assert(core.fault_active());
  assert(core.state() == rg::DeviceState::WATCHDOG_HOLD);
  assert(!core.watchdog_tick(2000));

  const float current[2] = {0.0f, 0.0f};
  const float target[2] = {0.1f, 0.1f};
  rg::Command motion = make_segment(2, target, current);
  assert(core.validate(motion) == rg::Rejection::FaultStateActive);

  rg::Command reset = {};
  reset.version = rg::kProtocolVersion;
  reset.type = "reset_fault";
  reset.device_id = kDeviceId;
  reset.boot_id = kBootId;
  reset.command_id = "reset-1";
  reset.sequence = 2;
  assert(core.validate(reset) == rg::Rejection::LocalResetRequired);
  core.authorize_local_reset();
  assert(core.validate(reset) == rg::Rejection::None);
  core.accept(reset, 2001);
  assert(!core.fault_active());
  assert(core.state() == rg::DeviceState::IDLE);
}

void test_emergency_stop_cannot_be_cleared_by_software() {
  rg::ProtocolCore core(make_limits());
  core.on_emergency_stop();
  assert(core.emergency_stop_asserted());
  assert(core.fault_active());

  rg::Command reset = {};
  reset.version = rg::kProtocolVersion;
  reset.type = "reset_fault";
  reset.device_id = kDeviceId;
  reset.boot_id = kBootId;
  reset.command_id = "reset-estop";
  reset.sequence = 1;
  assert(core.validate(reset) == rg::Rejection::FaultStateActive);

  core.on_emergency_stop_released();
  assert(!core.emergency_stop_asserted());
  assert(core.validate(reset) == rg::Rejection::LocalResetRequired);
  core.authorize_local_reset();
  assert(core.validate(reset) == rg::Rejection::None);
  core.accept(reset, 100);
  assert(!core.fault_active());
}

}  // namespace

int main() {
  test_accepts_bounded_motion_and_advances_sequence();
  test_rejects_invalid_protocol_identity_sequence_and_command_id();
  test_rejects_joint_count_non_finite_and_position_limits();
  test_rejects_expired_and_over_velocity_commands();
  test_idempotency_cache_replay_and_conflict();
  test_watchdog_latches_until_local_reset();
  test_emergency_stop_cannot_be_cleared_by_software();
  std::cout << "RecoverGraph ESP32 protocol-core conformance: PASS\n";
  return 0;
}
