"""Local Robot Studio API. Bind to loopback and proxy through the authenticated app."""

from .app import create_app
from .registry import RobotStudioRegistry

__all__ = ["RobotStudioRegistry", "create_app"]
