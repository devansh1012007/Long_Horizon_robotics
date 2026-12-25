# ESP32 controller firmware

**Status:** reference firmware; requires board-specific commissioning before any actuator output.
**Protocol:** Robotics Platform Specification §6.3 and
`recovergraph/docs/robotics/esp32-protocol.md`.

This firmware is the low-level USB-serial controller for RecoverGraph. The
local edge runtime owns planning, perception, diagnostics and command
supervision. The ESP32 validates bounded commands, enforces device-side
limits, monitors its heartbeat watchdog, latches the physical e-stop and
reports acknowledgements and telemetry.

## Safety defaults

The committed `actuator_config.h` is intentionally uncommissioned:

- zero configured joints;
- `RG_CONFIGURATION_APPROVED=0`;
- `RG_ACTUATOR_OUTPUT_ENABLED=0`;
- e-stop and local-reset pins unset;
- independent power interlock not verified.

In this configuration the sketch does not initialize the PCA9685 or issue
PWM commands. A trajectory command is rejected because no approved actuator
configuration exists. Do not change the defaults by guessing GPIO assignments,
servo pulse endpoints, offsets or joint limits.

Physical actuator output requires a generated, profile-bound configuration
after board pinout verification, per-joint mechanical/PWM calibration,
physical emergency-stop and local-reset wiring, and an independently verified
power interlock. The emergency-stop power path must remain independent of this
firmware.

Open-loop hobby-servo telemetry is explicitly marked `commanded`; it is not
encoder feedback or a measured joint position.

## Build and native protocol tests

From this directory:

```bash
# Native C++11 protocol conformance tests (no ESP32 hardware required)
g++ -std=c++11 -Wall -Wextra -Werror -I. \
  tests/protocol_core_test.cpp -o /tmp/recovergraph-protocol-test
/tmp/recovergraph-protocol-test

# Default, non-actuating ESP32 image
pio run -e esp32dev
```

The PlatformIO target uses the ESP32 Arduino framework and ArduinoJson for
JSON-Lines parsing. The native test suite exercises bounded commands,
identity and boot-session checks, stale sequences, non-finite values,
position and velocity limits, expiry, idempotency, watchdog latching,
emergency-stop latching and local fault reset.

## Wire protocol

The controller accepts versioned JSON Lines over USB serial:

- `hello` negotiates the device identity and boot session;
- `heartbeat` refreshes the watchdog;
- `trajectory_segment` accepts one bounded segment at a time;
- `stop` requests a stop;
- `reset_fault` only succeeds after local reset authorization;
- telemetry carries sequence, boot ID, capture time, commanded positions,
  fault state and emergency-stop state.

A motion segment is acknowledged after it completes, or after it has been
stopped/rejected. Repeating the same command ID and payload replays the
cached response without repeating the actuator action; reusing an ID for
different content is rejected.

## Hardware validation status

The CI build and native protocol tests do not prove that a physical board,
servo, power supply, e-stop circuit or robot arm is safe. No physical ESP32
board or actuator is claimed tested by this repository change. Hardware
commissioning must be performed on the actual bench setup and reviewed
independently before enabling output.
