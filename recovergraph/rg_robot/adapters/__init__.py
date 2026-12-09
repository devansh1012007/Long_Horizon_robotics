"""Hardware and simulation backends (§4.1).

Every backend implements the standard adapter contract. The environment
attribute (§3.1) makes it impossible to present simulated data as physical
measurements: ``kinematic_simulation``, ``mujoco_simulation`` and
``hardware`` are distinct, explicit and displayed as such in Robot Studio.
"""
from .esp32 import Esp32RobotAdapter, SimulatedEsp32Device
from .simulation import KinematicSimAdapter

__all__ = ["Esp32RobotAdapter", "KinematicSimAdapter", "SimulatedEsp32Device"]
