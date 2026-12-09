# ESP32 controller firmware (reference skeleton)

**Status:** reference skeleton — Milestone 2 (bring-up) is pending.
**Protocol:** robotics platform spec §6.3; see
`recovergraph/docs/robotics/esp32-protocol.md` for the envelope, message
table, rejection reasons, watchdog and safe-state policy.

## Responsibilities (§6.1)

This firmware owns low-level actuator communication only: joint target
updates, local trajectory buffering, the watchdog, command validation,
limit enforcement, the physical emergency-stop input and telemetry.
The RecoverGraph task planner, Bayesian diagnosis and camera perception
run on the edge computer — never here (§6.1).

## Layout

```
firmware/esp32_controller/
  README.md            this file
  protocol_core.h      device-side state machine + validation (C++, header-only)
  esp32_controller.ino Arduino/ESP32 sketch: JSON Lines over serial/TCP
```

`protocol_core.h` is deliberately dependency-free so it can be compiled
and conformance-tested host-side with g++ (the IRobots `protocol_core.h`
pattern, absorbed). The sketch wires it to Serial, a TCP server and the
servo/PWM driver; those integrations are Milestone 2 work and are
clearly marked.

## Build

Arduino IDE / PlatformIO (`espressif32` platform). Library dependencies
for bring-up (not needed to compile `protocol_core.h`):

- `ArduinoJson` (JSON Lines parsing)
- `ESP32Servo` or `Adafruit PWM Servo Driver` (PCA9685) per the robot
  profile's actuator types (§6.2)

## Safety rules encoded here (§6.3-6.5)

1. Reject invalid versions, duplicate/stale sequences, invalid joint
   counts, non-finite values, out-of-range targets, expired commands and
   any motion while faulted or e-stopped — with a machine-readable
   reason.
2. Watchdog: no heartbeat within `WATCHDOG_TIMEOUT_MS` → stop accepting
   motion, enter the configured safe state (hold position for the
   reference hobby-servo arm), publish the fault once the link returns.
3. Emergency stop is a hardware input; remote `stop`/`reset_fault` are
   software requests and can never bypass it.
4. Limits are enforced on-device from the generated robot configuration
   (defence in depth; the host validates too).
