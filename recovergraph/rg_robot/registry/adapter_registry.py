"""Adapter registry (platform spec §4.1, §12.1 device registry).

Adapters register factories under a stable key (the same key referenced by
``RobotProfile.robot.adapter``). The registry never instantiates anything
at import time, so importing it stays side-effect free and testable.
"""
from __future__ import annotations

from collections.abc import Callable

from ..interfaces.robot_adapter import AdapterError


class AdapterRegistry:
    """Registry of adapter factories keyed by adapter name (§4.1)."""

    def __init__(self) -> None:
        self._factories: dict[str, Callable[[], object]] = {}

    def register(self, key: str, factory: Callable[[], object]) -> None:
        if not key or not key.strip():
            raise ValueError("adapter key must be non-empty")
        if key in self._factories:
            raise ValueError(f"adapter {key!r} already registered")
        self._factories[key] = factory

    def create(self, key: str, *args, **kwargs) -> object:
        """Instantiate the adapter registered under ``key``; arguments are
        forwarded to the adapter constructor (e.g. the ESP32 transport)."""
        if key not in self._factories:
            raise AdapterError(
                f"no adapter registered for {key!r}; registered: "
                f"{sorted(self._factories)}")
        return self._factories[key](*args, **kwargs)

    def registered(self) -> list:
        return sorted(self._factories)

    def __contains__(self, key: str) -> bool:
        return key in self._factories


_DEFAULT_REGISTRY: AdapterRegistry | None = None


def default_registry() -> AdapterRegistry:
    """Process-wide registry preloaded with the built-in adapters.

    Built-in backends (simulation, ESP32) are imported lazily so the
    heavyweight optional dependencies stay optional (§4.1). Factories
    forward constructor arguments, e.g. ``create("esp32_servo", transport)``.
    """
    global _DEFAULT_REGISTRY
    if _DEFAULT_REGISTRY is None:
        reg = AdapterRegistry()
        reg.register("kinematic_sim",
                    lambda *a, **k: __import__(
                        "rg_robot.adapters.simulation.kinematic_adapter",
                        fromlist=["KinematicSimAdapter"]
                    ).KinematicSimAdapter(*a, **k))
        reg.register("esp32_servo",
                    lambda *a, **k: __import__(
                        "rg_robot.adapters.esp32.esp32_adapter",
                        fromlist=["Esp32RobotAdapter"]
                    ).Esp32RobotAdapter(*a, **k))
        reg.register("ros2",
                    lambda *a, **k: __import__(
                        "rg_robot.adapters.ros2.ros2_adapter",
                        fromlist=["Ros2Adapter"]
                    ).Ros2Adapter(*a, **k))
        reg.register("vendor_sdk",
                    lambda driver, *a, **k: __import__(
                        "rg_robot.adapters.vendor.adapter",
                        fromlist=["VendorSdkAdapter"]
                    ).VendorSdkAdapter(driver, *a, **k))
        _DEFAULT_REGISTRY = reg
    return _DEFAULT_REGISTRY
