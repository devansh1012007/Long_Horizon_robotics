"""Calibrated low-level actuator output mappers.

These classes map SI joint targets into common driver units. They do not
perform I/O: a hardware adapter owns the transport, device lifecycle,
watchdog, acknowledgements and feedback path. Calibration values must come
from the actual actuator/controller and must not be inferred from defaults.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from numbers import Real
from typing import Protocol

from .profiles.robot_profile import ActuatorSpec, RobotProfile


class ActuatorMappingError(ValueError):
    """Invalid actuator calibration or target outside commissioned limits."""


@dataclass(frozen=True)
class ActuatorSignal:
    joint: str
    channel: int
    actuator_type: str
    position_value: int | float
    position_unit: str
    velocity_value: float | None = None
    velocity_unit: str | None = None

    def to_dict(self) -> dict:
        return {
            "joint": self.joint,
            "channel": self.channel,
            "actuator_type": self.actuator_type,
            "position_value": self.position_value,
            "position_unit": self.position_unit,
            "velocity_value": self.velocity_value,
            "velocity_unit": self.velocity_unit,
        }


class ActuatorOutputMapper(Protocol):
    actuator_type: str

    def encode(
        self,
        actuator: ActuatorSpec,
        position_rad: float,
        velocity_rad_s: float | None,
    ) -> ActuatorSignal: ...


def _finite_number(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ActuatorMappingError(f"{label} must be a finite numeric value")
    number = float(value)
    if not math.isfinite(number):
        raise ActuatorMappingError(f"{label} must be finite")
    return number


def _validate_target(
    actuator: ActuatorSpec,
    position_rad: float,
    velocity_rad_s: float | None,
) -> tuple[float, float | None]:
    position = _finite_number(position_rad, f"{actuator.joint}: target position")
    if not actuator.min_position <= position <= actuator.max_position:
        raise ActuatorMappingError(
            f"{actuator.joint}: {position:.6f} rad is outside commissioned limits "
            f"[{actuator.min_position:.6f}, {actuator.max_position:.6f}]")
    velocity = None
    if velocity_rad_s is not None:
        velocity = _finite_number(
            velocity_rad_s, f"{actuator.joint}: target velocity"
        )
        if abs(velocity) <= 0:
            raise ActuatorMappingError(f"{actuator.joint}: target velocity must be non-zero")
        if actuator.max_velocity is not None and abs(velocity) > actuator.max_velocity + 1e-9:
            raise ActuatorMappingError(
                f"{actuator.joint}: velocity {velocity:.6f} rad/s exceeds profile limit "
                f"{actuator.max_velocity:.6f} rad/s")
    return position, velocity


@dataclass(frozen=True)
class ServoPwmMapper:
    """Map radians into calibrated PWM pulse width; no default calibration."""

    pulse_min_us: float
    pulse_max_us: float
    actuator_type: str = "servo_pwm"
    direction: int = 1

    def __post_init__(self):
        minimum = _finite_number(self.pulse_min_us, "pulse_min_us")
        maximum = _finite_number(self.pulse_max_us, "pulse_max_us")
        if minimum <= 0 or maximum <= minimum:
            raise ActuatorMappingError("PWM calibration requires 0 < pulse_min_us < pulse_max_us")
        if (
            isinstance(self.direction, bool)
            or not isinstance(self.direction, int)
            or self.direction not in {-1, 1}
        ):
            raise ActuatorMappingError("PWM direction must be the integer -1 or 1")

    def encode(self, actuator, position_rad, velocity_rad_s=None) -> ActuatorSignal:
        position, velocity = _validate_target(actuator, position_rad, velocity_rad_s)
        if actuator.type != self.actuator_type:
            raise ActuatorMappingError(
                f"{actuator.joint}: mapper {self.actuator_type!r} cannot encode {actuator.type!r}")
        if actuator.channel is None:
            raise ActuatorMappingError(f"{actuator.joint}: PWM channel is not configured")
        ratio = (position - actuator.min_position) / (
            actuator.max_position - actuator.min_position)
        if self.direction < 0:
            ratio = 1.0 - ratio
        pulse = self.pulse_min_us + ratio * (
            self.pulse_max_us - self.pulse_min_us)
        return ActuatorSignal(
            joint=actuator.joint,
            channel=actuator.channel,
            actuator_type=self.actuator_type,
            position_value=round(pulse, 2),
            position_unit="microseconds",
            velocity_value=velocity,
            velocity_unit="radians_per_second" if velocity is not None else None,
        )


@dataclass(frozen=True)
class SmartServoTickMapper:
    """Map radians to a commissioned smart-servo encoder range."""

    ticks_per_revolution: int
    zero_tick: int
    direction: int = 1
    actuator_type: str = "smart_servo"

    def __post_init__(self):
        if (
            isinstance(self.ticks_per_revolution, bool)
            or not isinstance(self.ticks_per_revolution, int)
            or self.ticks_per_revolution <= 0
        ):
            raise ActuatorMappingError("ticks_per_revolution must be a positive integer")
        if (
            isinstance(self.zero_tick, bool)
            or not isinstance(self.zero_tick, int)
            or not 0 <= self.zero_tick <= self.ticks_per_revolution
        ):
            raise ActuatorMappingError("zero_tick must be an integer within the encoder range")
        if (
            isinstance(self.direction, bool)
            or not isinstance(self.direction, int)
            or self.direction not in {-1, 1}
        ):
            raise ActuatorMappingError("direction must be the integer -1 or 1")

    def encode(self, actuator, position_rad, velocity_rad_s=None) -> ActuatorSignal:
        position, velocity = _validate_target(actuator, position_rad, velocity_rad_s)
        if actuator.type != self.actuator_type:
            raise ActuatorMappingError(
                f"{actuator.joint}: mapper {self.actuator_type!r} cannot encode {actuator.type!r}")
        if actuator.channel is None:
            raise ActuatorMappingError(f"{actuator.joint}: smart-servo bus/channel is not configured")
        ticks_per_rad = self.ticks_per_revolution / (2.0 * math.pi)
        target = int(round(self.zero_tick + self.direction * position * ticks_per_rad))
        if not 0 <= target <= self.ticks_per_revolution:
            raise ActuatorMappingError(
                f"{actuator.joint}: mapped encoder value {target} exceeds configured tick range")
        velocity_ticks = (
            abs(velocity) * ticks_per_rad if velocity is not None else None
        )
        return ActuatorSignal(
            joint=actuator.joint,
            channel=actuator.channel,
            actuator_type=self.actuator_type,
            position_value=target,
            position_unit="encoder_ticks",
            velocity_value=velocity_ticks,
            velocity_unit="ticks_per_second" if velocity_ticks is not None else None,
        )


@dataclass(frozen=True)
class StepDirectionMapper:
    """Map radians into step counts and velocity into step-pulse frequency."""

    steps_per_revolution: int
    microsteps: int = 1
    zero_step: int = 0
    direction: int = 1
    actuator_type: str = "step_dir"

    def __post_init__(self):
        if (
            isinstance(self.steps_per_revolution, bool)
            or not isinstance(self.steps_per_revolution, int)
            or self.steps_per_revolution <= 0
        ):
            raise ActuatorMappingError("steps_per_revolution must be a positive integer")
        if (
            isinstance(self.microsteps, bool)
            or not isinstance(self.microsteps, int)
            or self.microsteps <= 0
        ):
            raise ActuatorMappingError("microsteps must be a positive integer")
        if isinstance(self.zero_step, bool) or not isinstance(self.zero_step, int):
            raise ActuatorMappingError("zero_step must be an integer")
        if (
            isinstance(self.direction, bool)
            or not isinstance(self.direction, int)
            or self.direction not in {-1, 1}
        ):
            raise ActuatorMappingError("direction must be the integer -1 or 1")

    def encode(self, actuator, position_rad, velocity_rad_s=None) -> ActuatorSignal:
        position, velocity = _validate_target(actuator, position_rad, velocity_rad_s)
        if actuator.type != self.actuator_type:
            raise ActuatorMappingError(
                f"{actuator.joint}: mapper {self.actuator_type!r} cannot encode {actuator.type!r}")
        if actuator.channel is None:
            raise ActuatorMappingError(f"{actuator.joint}: step/direction channel is not configured")
        steps_per_rad = (
            self.steps_per_revolution * self.microsteps / (2.0 * math.pi)
        )
        target = int(round(
            self.zero_step + self.direction * position * steps_per_rad
        ))
        frequency = (
            abs(velocity) * steps_per_rad if velocity is not None else None
        )
        return ActuatorSignal(
            joint=actuator.joint,
            channel=actuator.channel,
            actuator_type=self.actuator_type,
            position_value=target,
            position_unit="microsteps",
            velocity_value=frequency,
            velocity_unit="step_pulses_per_second" if frequency is not None else None,
        )


class ActuatorDriverRegistry:
    """Resolve calibrated output mappers by actuator type and optional channel.

    A type-wide mapper remains supported for shared calibration. When physical
    channels have different commissioning values, channel-specific mappers
    take precedence and never fall back to another channel's calibration.
    """

    def __init__(self):
        self._mappers: dict[str, ActuatorOutputMapper] = {}
        self._channel_mappers: dict[tuple[str, int], ActuatorOutputMapper] = {}

    def register(
        self,
        mapper: ActuatorOutputMapper,
        *,
        channel: int | None = None,
    ) -> None:
        actuator_type = mapper.actuator_type
        if not isinstance(actuator_type, str) or not actuator_type.strip():
            raise ValueError("actuator mapper type must be non-empty")
        if channel is None:
            if actuator_type in self._mappers:
                raise ValueError(f"actuator mapper {actuator_type!r} is already registered")
            self._mappers[actuator_type] = mapper
            return
        if isinstance(channel, bool) or not isinstance(channel, int) or channel < 0:
            raise ValueError("actuator mapper channel must be a non-negative integer")
        key = (actuator_type, channel)
        if key in self._channel_mappers:
            raise ValueError(
                f"actuator mapper {actuator_type!r} for channel {channel} is already registered"
            )
        self._channel_mappers[key] = mapper

    def encode(
        self,
        profile: RobotProfile,
        joint: str,
        position_rad: float,
        velocity_rad_s: float | None = None,
    ) -> ActuatorSignal:
        actuator = profile.actuator(joint)
        if actuator is None:
            raise ActuatorMappingError(f"joint {joint!r} has no actuator specification")
        mapper = None
        if actuator.channel is not None:
            mapper = self._channel_mappers.get((actuator.type, actuator.channel))
        if mapper is None:
            mapper = self._mappers.get(actuator.type)
        if mapper is None:
            channel_note = (
                f" on channel {actuator.channel}" if actuator.channel is not None else ""
            )
            raise ActuatorMappingError(
                f"no low-level output mapper registered for actuator type "
                f"{actuator.type!r}{channel_note}"
            )
        return mapper.encode(actuator, position_rad, velocity_rad_s)

    def registered(self) -> list[str]:
        return sorted(
            set(self._mappers)
            | {actuator_type for actuator_type, _ in self._channel_mappers}
        )


def default_actuator_driver_registry(
    *,
    pwm_calibration: dict[int, tuple[float, float] | tuple[float, float, int]] | None = None,
    smart_servo_calibration: dict[int, tuple[int, int, int]] | None = None,
    step_dir_calibration: dict[int, tuple[int, int, int, int]] | None = None,
) -> ActuatorDriverRegistry:
    """Build a registry from explicit per-channel commissioning values.

    No PWM, encoder or step calibration is assumed. A mapper is only
    registered for channels whose calibration has been supplied.
    """
    registry = ActuatorDriverRegistry()
    for channel, calibration in (pwm_calibration or {}).items():
        if len(calibration) == 2:
            minimum, maximum = calibration
            direction = 1
        elif len(calibration) == 3:
            minimum, maximum, direction = calibration
        else:
            raise ActuatorMappingError(
                "PWM channel calibration must contain min/max pulse and optional direction"
            )
        registry.register(
            ServoPwmMapper(minimum, maximum, direction=direction),
            channel=channel,
        )
    for channel, (ticks, zero, direction) in (smart_servo_calibration or {}).items():
        registry.register(SmartServoTickMapper(ticks, zero, direction), channel=channel)
    for channel, (steps, microsteps, zero, direction) in (step_dir_calibration or {}).items():
        registry.register(
            StepDirectionMapper(steps, microsteps, zero, direction),
            channel=channel,
        )
    return registry
