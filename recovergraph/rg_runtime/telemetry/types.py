"""Telemetry collection with freshness (platform spec §12.1, §17.4).

Buffers device telemetry samples with bounded memory and reports
staleness — old telemetry must be visibly stale, never silently fresh
(§15.2).
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass

from rg_robot.interfaces.robot_adapter import TelemetrySample


@dataclass
class TelemetryBuffer:
    max_samples: int = 500
    stale_after_s: float = 1.0

    def __post_init__(self) -> None:
        self._buffer: deque = deque(maxlen=self.max_samples)

    def push(self, sample: TelemetrySample) -> None:
        self._buffer.append(sample)

    def latest(self) -> TelemetrySample | None:
        return self._buffer[-1] if self._buffer else None

    def is_stale(self, now: float | None = None) -> bool:
        latest = self.latest()
        if latest is None:
            return True
        age = latest.age(now if now is not None else time.time())
        return not (0 <= age <= self.stale_after_s)

    def snapshot(self) -> list:
        return list(self._buffer)

    def clear(self) -> None:
        self._buffer.clear()
