# ESP32 controller protocol reference (v1)

**Status:** implemented host-side (`recovergraph/rg_robot/adapters/esp32/`),
reference firmware skeleton in `firmware/esp32_controller/`.
**Spec source:** robotics platform spec §6.3; ADR-010.

## Transport

JSON Lines (one JSON object per `\n`) over USB serial (default 115200 8N1)
or TCP. Units are SI: joint positions in **radians**, gripper width in
**metres**, durations in **milliseconds**. A binary transport may be added
later without changing the envelope semantics (§6.3).

## Envelope

Every message carries:

```json
{"version": 1, "type": "trajectory_segment", "device_id": "arm-001",
 "boot_id": "boot-ab12cd34", "sequence": 1042, "command_id": "cmd-018f...",
 "timestamp": 1765300000.123,
 "positions": [0.2, -0.4, 0.8, 0.1, 0.3, 0.0],
 "duration_ms": 800, "valid_for_ms": 400}
```

| Field | Meaning |
|---|---|
| `version` | protocol version; mismatch is rejected |
| `device_id` | target device; mismatch is rejected |
| `boot_id` | firmware boot session id; mismatch means the device rebooted — treat as a fault |
| `sequence` | strictly monotonic per direction; duplicates/stale are rejected |
| `command_id` | host-side id echoed in ack/nack for correlation |
| `timestamp` | host wall clock (seconds); with `valid_for_ms` bounds command age |
| payload fields | message-type specific |

## Host → device messages

| Type | Payload | Notes |
|---|---|---|
| `hello` | — | handshake; device replies with its capability manifest + boot id |
| `heartbeat` | — | cadence = profile `communication.heartbeat_ms` (default 250 ms) |
| `trajectory_segment` | `positions[]` (rad, profile joint order), `duration_ms`, `valid_for_ms` | bounded motion segment (§7.5) |
| `gripper` | `width` (m) or `open` (bool) | |
| `stop` | `mode` (`hold` \| `brake` \| `torque_off`) | software stop request (§6.5); not a substitute for the physical e-stop |
| `reset_fault` | — | clears fault/e-stop latch after local reset (§6.5) |

## Device → host messages

| Type | Payload | Notes |
|---|---|---|
| `hello` (reply) | `capabilities{...}`, `boot_id` | §4.2 capability manifest |
| `ack` | `status: "accepted"`, `command_id`, `sequence` | |
| `nack` | `status: "rejected"`, `reason`, `command_id`, `sequence` | reason = rejection table below |
| `telemetry` | `positions[]`, `commanded` (bool), `fault_active`, `emergency_stop` | `commanded: true` means positions are commanded, not measured (§4.1) |
| `fault` | `reason` | e.g. watchdog expiry published once the link returns (§6.4) |

## Rejection reasons (§6.3)

| Reason | Trigger |
|---|---|
| `malformed_message` | invalid JSON / missing fields |
| `invalid_protocol_version` | `version != 1` |
| `device_id_mismatch` | envelope addressed to another device |
| `boot_id_mismatch` | host holds a stale firmware session |
| `stale_sequence` | `sequence <= last_sequence` (also covers duplicates) |
| `invalid_joint_count` | positions length ≠ actuator count |
| `non_finite_value` | NaN/Inf in any target |
| `out_of_range` | target outside on-device limits (defence in depth) |
| `expired_command` | `now - timestamp > valid_for_ms` |
| `unknown_driver` | actuator/driver not configured |
| `fault_state_active` | motion while faulted or e-stopped (reset first) |

## Watchdog and safe state (§6.4)

- Heartbeats must arrive within the configured window (device default
  800 ms). On starvation the device: stops accepting new motion,
  finishes or aborts buffered motion per its validated policy, enters
  its configured safe state, and publishes the fault when the link
  returns.
- **There is no universal stop action.** For the reference hobby-servo
  arm, holding position (torque active) is the validated safe state —
  removing torque makes the arm collapse. For other mechanisms, torque
  removal may be required instead. This is configured per actuator
  system and physically validated (§6.4).
- Emergency stop is a hardware design requirement (§6.5): a physical
  input and firmware path that remote software can never override.
  `stop`/`reset_fault` over the wire are software requests only.

## Conformance

`SimulatedEsp32Device` implements this protocol exactly (including every
rejection above and the watchdog) and is paired with the host adapter
through an in-memory pipe for hardware-free conformance tests
(`recovergraph/tests/test_rg_robot.py`, §17.1/§17.2). The firmware
skeleton mirrors the same state machine in C++
(`firmware/esp32_controller/protocol_core.h`).
