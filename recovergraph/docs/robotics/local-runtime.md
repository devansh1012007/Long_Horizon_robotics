# RecoverGraph local robot runtime (Milestone 2)

The local runtime owns the device connection and decides whether a robot
command is allowed. It does not require the cloud research engine, browser
or dashboard to be running. The first transport is USB serial JSON Lines;
the existing TCP transport is retained for provisioned local networks.

## Install

From the repository's RecoverGraph package directory:

    pip install -e ".[dev,hardware]"

pyserial is optional and is only needed for USB discovery / serial links.
The protocol simulator uses an in-memory pipe and needs no hardware packages.

## Local diagnostics

Validate a profile:

    recovergraph-runtime check-profile \
      --profile rg_robot/profiles/examples/desktop_arm_001.yaml

Discover local serial devices:

    recovergraph-runtime discover

Inspect a device without moving it:

    recovergraph-runtime status \
      --profile rg_robot/profiles/examples/desktop_arm_001.yaml \
      --port /dev/ttyUSB0

Run a hardware-free protocol simulation:

    recovergraph-runtime status \
      --profile rg_robot/profiles/examples/desktop_arm_001.yaml \
      --simulate

## Bounded local trajectory

A trajectory JSON file contains the exact profile joint order, strictly
increasing times in seconds and one joint-position row per time:

    {
      "joint_names": ["base_joint", "shoulder_joint", "elbow_joint",
                      "wrist_joint_1", "wrist_joint_2", "wrist_joint_3"],
      "times": [0.0, 0.1, 0.2],
      "positions": [
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.02, 0.0, -0.02, 0.0, 0.0, 0.0],
        [0.04, 0.0, -0.04, 0.0, 0.0, 0.0]
      ]
    }

For a local simulation, include --simulate. For physical hardware, include a
commissioning YAML file created only after the checks described below, and
explicitly acknowledge the motion request:

    recovergraph-runtime run-trajectory \
      --profile rg_robot/profiles/examples/desktop_arm_001.yaml \
      --trajectory trajectory.json \
      --commissioning commissioning.yaml \
      --scene scene.json \
      --port /dev/ttyUSB0 \
      --operator operator-id \
      --acknowledge-motion

Every waypoint is sent as a separate bounded segment and must receive a
matching device acknowledgement. The local runtime writes a JSONL execution
ledger containing command IDs, sequence numbers, safety verdicts and device
acknowledgements. No cloud request is made.

## Physical commissioning gate

The bundled commissioning.example.yaml is deliberately unapproved. It must
not be copied unchanged to a robot. The runtime requires a record bound to
the exact robot ID, profile version and calibration version. Required checks
include mechanical mounting, power interlock, actuator mapping, joint zeros,
joint limits, stop behavior, physical emergency stop, workspace limits and
operator supervision. Profiles that require camera and calibration also
require those checks to be attested.

Hobby servos without encoders report commanded angles, not measured joint
positions. The initial state must be established by the documented local
commissioning process; the runtime does not invent a measured pose.

## Firmware output policy

The firmware defaults to actuator output disabled. The serial protocol,
handshake and diagnostics can be tested without enabling PWM. Enabling
PCA9685 output requires a generated actuator configuration containing
calibrated per-joint pulse endpoints, validated profile limits, the
board-specific physical e-stop input and a dedicated local reset input. The
default sketch does not guess servo pulse ranges or ESP32 pin assignments.

The physical e-stop power-interlock circuit must be independent of browser,
cloud and firmware application logic. Firmware e-stop telemetry is an
additional observation, not a replacement for a hardwired power path.

This phase does not establish a safety certification. First bring-up and
hardware acceptance tests must be performed in a controlled, supervised
workspace with the actuator power stage isolated until the commissioning
record and generated firmware configuration have been checked.
