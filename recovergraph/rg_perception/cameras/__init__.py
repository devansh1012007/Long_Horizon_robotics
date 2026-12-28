"""Camera sources (§5.1)."""
from .camera_source import CameraFrame, CameraSource, FrameHealth
from .esp32_cam import Esp32CamSource, extract_jpeg_frames, fetch_jpeg
from .rtsp_camera import RtspCameraSource
from .usb_camera import UsbCameraSource

__all__ = [
    "CameraFrame", "CameraSource", "Esp32CamSource", "FrameHealth",
    "RtspCameraSource", "UsbCameraSource", "extract_jpeg_frames", "fetch_jpeg",
]
