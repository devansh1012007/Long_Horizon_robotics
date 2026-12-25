// RecoverGraph ESP32 reference controller — local USB serial transport.
// Motion output is disabled unless a commissioning tool generates and
// replaces actuator_config.h with a profile-bound, physically verified setup.
// The physical e-stop power path must be wired independently of this sketch.

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include "actuator_config.h"
#include "protocol_core.h"

#if RG_ACTUATOR_OUTPUT_ENABLED
  #if !RG_CONFIGURATION_APPROVED
    #error "Actuator output requires RG_CONFIGURATION_APPROVED=1"
  #endif
  #if RG_JOINT_COUNT < 1
    #error "Actuator output requires at least one configured joint"
  #endif
  #if RG_ESTOP_PIN < 0 || RG_LOCAL_RESET_PIN < 0
    #error "Actuator output requires physical e-stop and local-reset inputs"
  #endif
  #if !RG_EXTERNAL_POWER_INTERLOCK_VERIFIED
    #error "Actuator output requires a verified independent power interlock"
  #endif
  #include <Adafruit_PWMServoDriver.h>
  Adafruit_PWMServoDriver pca9685(RG_PCA9685_ADDRESS);
#endif

static const int kLineCapacity = 1536;
static const int kMaxJoints = 16;
static const uint32_t kTelemetryPeriodMs = 100;
static char line_buffer[kLineCapacity];
static size_t line_length = 0;
static char boot_id[24];
static uint32_t device_sequence = 0;
static bool fault_event_pending = false;
static const char* pending_fault_reason = "device_fault";
static bool estop_available = false;
static bool reset_pin_previous_high = true;
static volatile bool estop_interrupt_seen = false;
static double host_clock_epoch_ms = 0.0;
static uint32_t host_clock_anchor_ms = 0;
static bool host_clock_synchronized = false;
static uint32_t last_telemetry_ms = 0;

static float current_positions[kMaxJoints];
static float segment_start_positions[kMaxJoints];
static float segment_target_positions[kMaxJoints];
static uint32_t segment_start_ms = 0;
static uint32_t segment_duration_ms = 0;
static bool segment_active = false;
static bool pending_segment_ack = false;
static char pending_segment_command_id[rg::kCommandIdMax + 1];
static uint32_t pending_segment_sequence = 0;
static uint64_t pending_segment_fingerprint = 0;

static const int kJointCount = RG_JOINT_COUNT;
static const rg::JointLimits kLimits = {
  RG_JOINT_COUNT,
  RG_DEVICE_ID,
  boot_id,
  RG_JOINT_LOWER,
  RG_JOINT_UPPER,
  RG_JOINT_MAX_VELOCITY,
  RG_ACTUATOR_OUTPUT_ENABLED && RG_CONFIGURATION_APPROVED,
  RG_ESTOP_PIN >= 0,
  RG_LOCAL_RESET_PIN >= 0
};
static rg::ProtocolCore core(kLimits);

static uint32_t next_device_sequence() {
  ++device_sequence;
  if (device_sequence == 0) ++device_sequence;
  return device_sequence;
}

static uint64_t fnv1a_update(uint64_t hash, const uint8_t* bytes, size_t size) {
  for (size_t i = 0; i < size; ++i) {
    hash ^= bytes[i];
    hash *= 1099511628211ULL;
  }
  return hash;
}

static uint64_t fingerprint_command(JsonObjectConst object) {
  // Hash only message type + payload. Envelope sequence/timestamp are
  // deliberately excluded so a retry with a fresh sequence remains idempotent.
  uint64_t hash = 1469598103934665603ULL;
  const char* fields[] = {
    "version", "type", "device_id", "boot_id", "positions",
    "duration_ms", "valid_for_ms", "width", "open", "mode"
  };
  for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i) {
    const char* field = fields[i];
    if (!object.containsKey(field)) continue;
    hash = fnv1a_update(hash, reinterpret_cast<const uint8_t*>(field),
                        strlen(field));
    String encoded;
    serializeJson(object[field], encoded);
    hash = fnv1a_update(hash,
                        reinterpret_cast<const uint8_t*>(encoded.c_str()),
                        encoded.length());
  }
  return hash;
}

static void send_response(const char* type, uint32_t sequence,
                          const char* command_id, const char* status,
                          const char* reason) {
  StaticJsonDocument<384> response;
  response["version"] = rg::kProtocolVersion;
  response["type"] = type;
  response["device_id"] = RG_DEVICE_ID;
  response["boot_id"] = boot_id;
  response["sequence"] = sequence;
  response["timestamp"] = host_clock_synchronized
      ? (host_clock_epoch_ms +
         static_cast<double>(millis() - host_clock_anchor_ms)) / 1000.0
      : 0.0;
  if (command_id != nullptr && command_id[0] != '\0') {
    response["command_id"] = command_id;
  }
  if (status != nullptr) response["status"] = status;
  if (reason != nullptr) response["reason"] = reason;
  serializeJson(response, Serial);
  Serial.println();
}

static void send_ack(uint32_t sequence, const char* command_id,
                     bool accepted, const char* reason = nullptr) {
  send_response(accepted ? "ack" : "nack", sequence, command_id,
                accepted ? "accepted" : "rejected", reason);
}

static void finish_pending_segment_ack(
    bool accepted,
    const char* reason = nullptr,
    rg::Rejection rejection = rg::Rejection::None) {
  if (!pending_segment_ack) return;
  core.remember_command(
      pending_segment_command_id,
      pending_segment_fingerprint,
      accepted,
      rejection
  );
  send_ack(
      pending_segment_sequence,
      pending_segment_command_id,
      accepted,
      reason
  );
  pending_segment_ack = false;
  pending_segment_command_id[0] = '\0';
  pending_segment_sequence = 0;
  pending_segment_fingerprint = 0;
}

static void publish_fault_if_pending() {
  if (!fault_event_pending) return;
  const char* reason = pending_fault_reason;
  fault_event_pending = false;
  send_response("fault", next_device_sequence(), nullptr, nullptr, reason);
}

static void send_hello(uint32_t sequence, const char* command_id) {
  StaticJsonDocument<640> response;
  response["version"] = rg::kProtocolVersion;
  response["type"] = "hello";
  response["device_id"] = RG_DEVICE_ID;
  response["boot_id"] = boot_id;
  response["sequence"] = sequence;
  response["timestamp"] = (host_clock_epoch_ms +
      static_cast<double>(millis() - host_clock_anchor_ms)) / 1000.0;
  if (command_id != nullptr && command_id[0] != '\0') {
    response["command_id"] = command_id;
  }

  JsonObject capabilities = response.createNestedObject("capabilities");
  capabilities["device_id"] = RG_DEVICE_ID;
  capabilities["adapter"] = "esp32_servo";
  capabilities["protocol_version"] = "1.0";
  capabilities["actuator_count"] = RG_JOINT_COUNT;
  capabilities["joint_control"] = RG_ACTUATOR_OUTPUT_ENABLED &&
                                    RG_CONFIGURATION_APPROVED;
  capabilities["joint_feedback"] = false;
  capabilities["cartesian_control"] = false;
  capabilities["gripper"] = false;
  capabilities["velocity_control"] = false;
  capabilities["trajectory_buffering"] = false;
  capabilities["emergency_stop_input"] = estop_available &&
      RG_EXTERNAL_POWER_INTERLOCK_VERIFIED;
  capabilities["camera"] = false;
  serializeJson(response, Serial);
  Serial.println();
}

static void send_telemetry() {
  StaticJsonDocument<768> response;
  response["version"] = rg::kProtocolVersion;
  response["type"] = "telemetry";
  response["device_id"] = RG_DEVICE_ID;
  response["boot_id"] = boot_id;
  response["sequence"] = next_device_sequence();
  response["timestamp"] = (host_clock_epoch_ms +
      static_cast<double>(millis() - host_clock_anchor_ms)) / 1000.0;
  JsonArray positions = response.createNestedArray("positions");
  for (int i = 0; i < kJointCount; ++i) positions.add(current_positions[i]);
  response["commanded"] = true;
  response["fault_active"] = core.fault_active();
  response["emergency_stop"] = core.emergency_stop_asserted();
  serializeJson(response, Serial);
  Serial.println();
}

#if RG_ACTUATOR_OUTPUT_ENABLED
static uint16_t pulse_us_to_ticks(int pulse_us) {
  const float ticks = static_cast<float>(pulse_us) *
      static_cast<float>(RG_PWM_FREQUENCY_HZ) * 4096.0f / 1000000.0f;
  return static_cast<uint16_t>(constrain(static_cast<int>(lroundf(ticks)), 0, 4095));
}

static void write_joint_position(int index, float position_rad) {
  const float low = RG_JOINT_LOWER[index];
  const float high = RG_JOINT_UPPER[index];
  const float fraction = (position_rad - low) / (high - low);
  const float pulse = static_cast<float>(RG_PULSE_MIN_US[index]) +
      fraction * static_cast<float>(RG_PULSE_MAX_US[index] -
                                    RG_PULSE_MIN_US[index]);
  pca9685.setPWM(RG_SERVO_CHANNEL[index], 0,
                 pulse_us_to_ticks(static_cast<int>(lroundf(pulse))));
}

static void update_motion() {
  if (!segment_active) return;
  const uint32_t elapsed = millis() - segment_start_ms;
  const float fraction = segment_duration_ms == 0 ? 1.0f :
      constrain(static_cast<float>(elapsed) /
                static_cast<float>(segment_duration_ms), 0.0f, 1.0f);
  for (int i = 0; i < kJointCount; ++i) {
    current_positions[i] = segment_start_positions[i] +
        fraction * (segment_target_positions[i] - segment_start_positions[i]);
    write_joint_position(i, current_positions[i]);
  }
  if (fraction >= 1.0f) {
    segment_active = false;
    core.on_motion_completed();
    finish_pending_segment_ack(true);
  }
}
#else
static void update_motion() {
  // Deliberately no servo/PWM calls in the default uncommissioned firmware.
}
#endif

static void schedule_segment(const float* target, uint32_t duration_ms) {
#if RG_ACTUATOR_OUTPUT_ENABLED
  for (int i = 0; i < kJointCount; ++i) {
    segment_start_positions[i] = current_positions[i];
    segment_target_positions[i] = target[i];
  }
  segment_start_ms = millis();
  segment_duration_ms = duration_ms;
  segment_active = true;
#else
  (void)target;
  (void)duration_ms;
#endif
}

static void process_line(char* line) {
  StaticJsonDocument<1024> document;
  DeserializationError parse_error = deserializeJson(document, line);
  if (parse_error) {
    send_ack(0, nullptr, false, "malformed_message");
    return;
  }
  JsonObjectConst object = document.as<JsonObjectConst>();
  const char* type = object["type"] | "";
  const char* device_id = object["device_id"] | "";
  const char* message_boot_id = object["boot_id"] | "";
  const char* command_id = object["command_id"] | "";
  const int version = object["version"] | 0;
  const uint32_t sequence = object["sequence"] | 0;
  const double timestamp = object["timestamp"] | 0.0;
  if (type[0] == '\0' || device_id[0] == '\0' ||
      !object["version"].is<int>() || !object["sequence"].is<uint32_t>() ||
      !object["timestamp"].is<double>() || !isfinite(timestamp)) {
    send_ack(sequence, command_id, false, "malformed_message");
    return;
  }

  if (strcmp(type, "hello") == 0) {
    if (strcmp(device_id, RG_DEVICE_ID) != 0 ||
        version != rg::kProtocolVersion) {
      send_ack(sequence, command_id, false,
               version != rg::kProtocolVersion
                   ? "invalid_protocol_version" : "device_id_mismatch");
      return;
    }
    host_clock_epoch_ms = timestamp * 1000.0;
    host_clock_anchor_ms = millis();
    host_clock_synchronized = true;
  }
  const double estimated_host_now_ms = host_clock_epoch_ms +
      static_cast<double>(millis() - host_clock_anchor_ms);
  const int32_t age_ms = host_clock_synchronized
      ? static_cast<int32_t>(estimated_host_now_ms - timestamp * 1000.0)
      : 2147483647;

  float targets[kMaxJoints];
  int target_count = 0;
  JsonArrayConst positions = object["positions"].as<JsonArrayConst>();
  if (strcmp(type, "trajectory_segment") == 0) {
    if (positions.isNull() || positions.size() > kMaxJoints) {
      send_ack(sequence, command_id, false, "invalid_joint_count");
      return;
    }
    target_count = static_cast<int>(positions.size());
    int index = 0;
    for (JsonVariantConst value : positions) {
      if (!value.is<float>() && !value.is<double>() && !value.is<int>()) {
        send_ack(sequence, command_id, false, "non_finite_value");
        return;
      }
      targets[index] = value.as<float>();
      if (!isfinite(targets[index])) {
        send_ack(sequence, command_id, false, "non_finite_value");
        return;
      }
      ++index;
    }
  }

  const uint64_t fingerprint = fingerprint_command(object);
  rg::Command command{};
  command.version = version;
  command.type = type;
  command.device_id = device_id;
  command.boot_id = message_boot_id;
  command.command_id = command_id;
  command.sequence = sequence;
  command.command_age_ms = age_ms;
  command.valid_for_ms = object["valid_for_ms"] | 0U;
  command.duration_ms = object["duration_ms"] | 0U;
  command.positions = target_count > 0 ? targets : nullptr;
  command.position_count = target_count;
  command.current_positions = current_positions;
  command.fingerprint = fingerprint;
  command.stop_mode = object["mode"] | "hold";

  if (pending_segment_ack &&
      strcmp(command_id, pending_segment_command_id) == 0) {
    if (fingerprint == pending_segment_fingerprint) {
      // The original bounded segment is still running. Keep the host waiting
      // for its one eventual ACK; never schedule a second copy.
      return;
    }
    send_ack(sequence, command_id, false, "command_id_conflict");
    return;
  }

  const rg::CachedCommandResult cached = core.lookup_command(
      command_id, fingerprint);
  if (cached == rg::CachedCommandResult::REPLAY_ACCEPTED) {
    send_ack(sequence, command_id, true);
    return;
  }
  if (cached == rg::CachedCommandResult::REPLAY_REJECTED) {
    send_ack(sequence, command_id, false, "previous_command_rejected");
    return;
  }
  if (cached == rg::CachedCommandResult::COMMAND_ID_CONFLICT) {
    send_ack(sequence, command_id, false, "command_id_conflict");
    return;
  }

  const rg::Rejection rejection = core.validate(command);
  if (rejection != rg::Rejection::None) {
    send_ack(sequence, command_id, false, rg::rejection_name(rejection));
    return;
  }

  if (strcmp(type, "hello") == 0) {
    core.accept(command, millis());
    send_hello(sequence, command_id);
    return;
  }
  if (strcmp(type, "heartbeat") == 0) {
    core.accept(command, millis());
    return;
  }
  if (strcmp(type, "stop") == 0) {
    if (segment_active) {
      update_motion();
      if (segment_active) {
        segment_active = false;
        core.on_motion_stopped();
        finish_pending_segment_ack(
            false, "stopped_by_operator", rg::Rejection::FaultStateActive);
      }
    }
    core.accept(command, millis());
    core.remember_command(command_id, fingerprint, true, rg::Rejection::None);
    send_ack(sequence, command_id, true);
    return;
  }
  if (strcmp(type, "reset_fault") == 0) {
    core.accept(command, millis());
    core.remember_command(command_id, fingerprint, true, rg::Rejection::None);
    send_ack(sequence, command_id, true);
    publish_fault_if_pending();
    return;
  }
  if (strcmp(type, "trajectory_segment") == 0) {
    if (segment_active) {
      send_ack(sequence, command_id, false, "unknown_driver");
      return;
    }
    schedule_segment(targets, command.duration_ms);
    core.accept(command, millis());
    const size_t command_id_length = strlen(command_id);
    memcpy(pending_segment_command_id, command_id, command_id_length + 1);
    pending_segment_sequence = sequence;
    pending_segment_fingerprint = fingerprint;
    pending_segment_ack = true;
    return;
  }
  send_ack(sequence, command_id, false, "unknown_driver");
}

static void estop_isr() {
  estop_interrupt_seen = true;
}

static void update_physical_inputs() {
#if RG_ESTOP_PIN >= 0
  const bool asserted = digitalRead(RG_ESTOP_PIN) == LOW;
  // Latch an interrupt pulse even if the contact is released before loop().
  if (estop_interrupt_seen) {
    estop_interrupt_seen = false;
    if (!core.emergency_stop_asserted()) {
      core.on_emergency_stop();
      segment_active = false;
      finish_pending_segment_ack(
          false, "emergency_stop", rg::Rejection::FaultStateActive);
      fault_event_pending = true;
      pending_fault_reason = "emergency_stop";
    }
  }
  if (asserted) {
    if (!core.emergency_stop_asserted()) {
      core.on_emergency_stop();
      segment_active = false;
      finish_pending_segment_ack(
          false, "emergency_stop", rg::Rejection::FaultStateActive);
      fault_event_pending = true;
      pending_fault_reason = "emergency_stop";
    }
  } else {
    core.on_emergency_stop_released();
  }
#endif
#if RG_LOCAL_RESET_PIN >= 0
  const bool reset_pin_high = digitalRead(RG_LOCAL_RESET_PIN) != LOW;
  // A reset-button edge only authorizes a reset after a fault is latched.
  // Holding the button before a fault cannot pre-authorize a later reset.
  if (!reset_pin_high && reset_pin_previous_high && core.fault_active()) {
    core.authorize_local_reset();
  }
  reset_pin_previous_high = reset_pin_high;
#endif
}

void setup() {
  Serial.begin(115200);
  const uint32_t boot_number = esp_random();
  snprintf(boot_id, sizeof(boot_id), "boot-%08lx",
           static_cast<unsigned long>(boot_number));

  for (int i = 0; i < kJointCount; ++i) {
    current_positions[i] = RG_INITIAL_POSITION_RAD[i];
  }

#if RG_ESTOP_PIN >= 0
  pinMode(RG_ESTOP_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RG_ESTOP_PIN), estop_isr, FALLING);
  estop_available = RG_EXTERNAL_POWER_INTERLOCK_VERIFIED;
#endif
#if RG_LOCAL_RESET_PIN >= 0
  pinMode(RG_LOCAL_RESET_PIN, INPUT_PULLUP);
  reset_pin_previous_high = digitalRead(RG_LOCAL_RESET_PIN) != LOW;
#endif

#if RG_ACTUATOR_OUTPUT_ENABLED
  Wire.begin();
  pca9685.begin();
  pca9685.setPWMFreq(RG_PWM_FREQUENCY_HZ);
  for (int i = 0; i < kJointCount; ++i) {
    write_joint_position(i, current_positions[i]);
  }
#endif
}

void loop() {
  update_physical_inputs();
  if (core.watchdog_tick(millis())) {
    segment_active = false;
    finish_pending_segment_ack(
        false, "watchdog_expired", rg::Rejection::FaultStateActive);
    fault_event_pending = true;
    pending_fault_reason = "watchdog_expired";
  }
  update_motion();

  while (Serial.available() > 0) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\n') {
      line_buffer[line_length] = '\0';
      process_line(line_buffer);
      line_length = 0;
    } else if (incoming != '\r') {
      if (line_length + 1 < sizeof(line_buffer)) {
        line_buffer[line_length++] = incoming;
      } else {
        line_length = 0;
        send_ack(0, nullptr, false, "malformed_message");
      }
    }
  }

  const uint32_t now = millis();
  if (host_clock_synchronized && now - last_telemetry_ms >= kTelemetryPeriodMs) {
    send_telemetry();
    last_telemetry_ms = now;
  }
  publish_fault_if_pending();
  delay(1);
}
