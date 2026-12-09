"""Registries for adapters and robots (§4.1, §12.1)."""
from .adapter_registry import AdapterRegistry, default_registry
from .robot_registry import ConnectionStates, RobotRegistration, RobotRegistry

__all__ = [
           "AdapterRegistry",
           "ConnectionStates",
           "RobotRegistration",
           "RobotRegistry",
           "default_registry",
]
