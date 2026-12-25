# ADR-010: ESP32 actuator protocol

- **Status:** Proposed
- **Date:** 2026-12-10
- **Decides:** Robotics platform spec §6 (open decisions 4/10)

## Context

The reference arm uses an ESP32 + PCA9685-class servo board for low-level
actuation. IRobots designed a joint-space NDJSON-over-TCP protocol with
sequence numbers, watchdog, e-stop/resume and device-side limit checks,
but its firmware remained a skeleton (see the absorption plan). The
platform spec §6.3 requires a versioned, framed protocol that rejects
malformed, stale, out-of-range and fault-state commands.

## Decision

- Versioned JSON Lines over USB serial or TCP (`rg_robot/adapters/esp32/
  protocol.py`), one JSON object per newline. Angles in radians,
  distances in metres (profile-native SI); actuator-native conversion is
  a firmware responsibility.
- Every message carries protocol version, device id, firmware boot id,
  message type, sequence, command id, timestamp and payload.
- Strict rejection reasons (§6.3): invalid protocol version, device/boot
  id mismatch, stale sequence, invalid joint count, non-finite values,
  out-of-range targets, expired commands, unknown driver, fault/e-stop
  state. `validate_command` implements the device-side rules once and is
  shared by the firmware-facing logic and the simulated device, so host
  and device semantics cannot drift.
- Watchdog: heartbeats at the profile cadence (250 ms default); on
  starvation the device stops accepting motion, holds position (the
  validated policy for hobby-servo arms, §6.4) and publishes the fault
  once the link returns. A universal safe state is explicitly NOT
  assumed.
- `SimulatedEsp32Device` speaks the protocol for conformance testing
  (§17.2) — the absorbed, generalized IRobots emulator pattern.

## Consequences

+ Protocol conformance is testable in CI without hardware.
+ Defence in depth: limits are enforced host-side (adapter), on the wire
  (validation) and on-device.
- The reference firmware (`firmware/esp32_controller/`) is a skeleton;
  bring-up on real hardware is Milestone 2.
- A binary transport may be added later if measurements justify it; the
  envelope stays the same (§6.3).

## Test requirements

§17.1 ESP32 protocol list: valid commands, malformed messages, sequence
gaps, duplicates, stale commands, watchdog, disconnection, e-stop input,
firmware restart — covered in `test_rg_robot.py`.
