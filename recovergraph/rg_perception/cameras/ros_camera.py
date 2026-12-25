"""ROS 2 camera topic source (platform spec §5.1) — planned.

Bridges ``sensor_msgs/Image`` topics into ``CameraSource`` for ROS 2 arms
(Milestone 6). rclpy stays optional: this module must import cleanly in
research environments without a ROS installation.
"""
from __future__ import annotations

from .camera_source import CameraFrame, CameraSource


class RosCameraSource(CameraSource):
    def __init__(self, topic: str):
        self.topic = topic

    def open(self) -> None:
        raise NotImplementedError(
            "ROS 2 camera topics are planned for Milestone 6 (§5.1)")

    def close(self) -> None: ...

    def is_open(self) -> bool:
        return False

    def capture(self, calibration_version: int = 0) -> CameraFrame | None:
        return None
