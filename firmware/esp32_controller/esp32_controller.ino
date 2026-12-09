// esp32_controller.ino — RecoverGraph ESP32 reference-arm sketch (§6).
//
// STATUS: reference skeleton. protocol_core.h is conformance-tested; the
// transport, JSON parsing and servo output marked [M2] are Milestone 2
// bring-up work (see README.md in this directory).
//
// Wire protocol: JSON Lines (one JSON object per '\n') over USB serial
// and WiFi TCP. Envelope and rejection semantics: §6.3,
// recovergraph/docs/robotics/esp32-protocol.md.

#include <WiFi.h>
#include "protocol_core.h"

// [M2] Generated from the robot profile (tools/gen_firmware_config.py in
// the IRobots pattern). Placeholder values for the reference arm only.
static const float kJointLower[] = {-1.2f, -1.0f, -1.5f, -1.0f, -1.0f, -1.5f};
static const float kJointUpper[] = { 1.2f,  1.0f,  1.5f,  1.0f,  1.0f,  1.5f};
static const int   kJointCount = 6;

rg::ProtocolCore core{rg::JointLimits{kJointCount, kJointLower, kJointUpper}};

static const unsigned long kHeartbeatPeriodMs = 250;   // §6.3 cadence
static unsigned long last_heartbeat_ms = 0;

// [M2] Physical emergency-stop input (§6.5) — hardware path, pin TBD.
// static const int kEstopPin = 27;

void setup() {
  Serial.begin(115200);
  // [M2] WiFi + TCP server (port 3333), servo/PWM driver init,
  // attachInterrupt(digitalPinToInterrupt(kEstopPin), on_estop, FALLING);
}

void loop() {
  const unsigned long now = millis();

  // §6.4 watchdog: heartbeat starvation -> hold position + fault.
  if (now - last_heartbeat_ms > rg::kWatchdogTimeoutMs &&
      !core.fault_active()) {
    core.on_watchdog_expired();
    publish_fault("watchdog_expired");   // published once link returns
  }

  // [M2] Non-blocking 10 ms control tick: parse JSON Lines from Serial
  // and the TCP client, run core.validate() -> accept() or nack(reason),
  // stream telemetry (positions + commanded=true + fault flags), drive
  // the actuators over duration_ms. The device NEVER runs task planning
  // or perception (§6.1).
  delay(10);
}

static void publish_fault(const char* reason) {
  (void)reason;  // [M2] emit {"version":1,"type":"fault","reason":...}
  Serial.println("// fault pending transport (M2)");
}

static void on_estop() {                 // §6.5: ISR path, cannot be bypassed
  core.on_emergency_stop();
}
