"""
CSI camera driver for MP-01.

Implements CameraInterface for CSI cameras on NVIDIA Jetson platforms
via GStreamer (`nvarguscamerasrc`), using the pipeline NVIDIA documents
for the L4T multimedia stack (the same one `jetson-inference` /
`jetson-utils` and the broader Jetson community use for OpenCV
capture).

IMPORTANT — verification status
--------------------------------
This implementation has NOT been run against real CSI/Jetson hardware:
no Jetson device was available in the environment this was written and
tested in. What IS verified, on this non-Jetson x86 host:

- `cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)` with a pipeline
  referencing a GStreamer element that doesn't exist
  (`nvarguscamerasrc` is NVIDIA-proprietary and only registered on
  L4T/Jetson) fails via `isOpened() == False` — not an exception, not a
  hang — confirming `initialize()`'s failure path below is reachable
  and returns cleanly rather than crashing the process.
- The pipeline string itself is exercised by unit tests for correct
  formatting (sensor-id, resolution, framerate, flip-method).

What is NOT verified: that this pipeline actually captures a valid
frame from a real CSI sensor, that `sensor-id` addressing matches your
specific carrier board's connector numbering, or that the negotiated
NV12->BGRx->BGR conversion chain is the most efficient path for your
Jetson's ISP/hardware decoder. Before flying with this driver: run it
against the real camera, confirm `actual_width`/`actual_height` and a
sustained frame rate match expectations, and check `nvvidconv`
`flip-method` matches how the sensor is physically mounted.
"""

import logging
from typing import Optional

import cv2
import numpy as np

from mp01_camera.camera_interfaces.camera_interface import CameraInterface

logger = logging.getLogger(__name__)


class CSICamera(CameraInterface):
    """
    CSI camera driver for NVIDIA Jetson platforms.

    Constructor parameters
    ----------------------
    sensor_id : int
        Camera sensor index on the CSI bus (0, 1, ...) as recognized by
        `nvarguscamerasrc`.
    width : int
        Requested capture width in pixels.
    height : int
        Requested capture height in pixels.
    fps : int
        Requested capture frame rate.
    flip_method : int
        `nvvidconv` flip-method (0-7); must match physical sensor
        mounting orientation. Defaults to 0 (no flip).
    """

    def __init__(
        self,
        sensor_id: int,
        width: int,
        height: int,
        fps: int,
        flip_method: int = 0,
    ):
        self._sensor_id = sensor_id
        self._width = width
        self._height = height
        self._fps = fps
        self._flip_method = flip_method
        self._cap: Optional[cv2.VideoCapture] = None

        self.actual_width: int = 0
        self.actual_height: int = 0

    def build_pipeline(self) -> str:
        """Build the nvarguscamerasrc GStreamer pipeline string."""
        return (
            f"nvarguscamerasrc sensor-id={self._sensor_id} ! "
            f"video/x-raw(memory:NVMM), width=(int){self._width}, "
            f"height=(int){self._height}, format=(string)NV12, "
            f"framerate=(fraction){self._fps}/1 ! "
            f"nvvidconv flip-method={self._flip_method} ! "
            f"video/x-raw, width=(int){self._width}, "
            f"height=(int){self._height}, format=(string)BGRx ! "
            f"videoconvert ! video/x-raw, format=(string)BGR ! "
            f"appsink drop=1 max-buffers=1"
        )

    def initialize(self) -> bool:
        pipeline = self.build_pipeline()

        try:
            self._cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        except cv2.error:
            logger.exception(
                "sensor-id=%d: cv2.VideoCapture raised opening the "
                "nvarguscamerasrc pipeline.", self._sensor_id,
            )
            self._cap = None
            return False

        if not self._cap.isOpened():
            logger.error(
                "sensor-id=%d: failed to open via GStreamer/"
                "nvarguscamerasrc. This driver requires an NVIDIA "
                "Jetson with the L4T multimedia stack — if you are "
                "seeing this on non-Jetson hardware, that is expected; "
                "on real Jetson hardware, check `sensor-id`, that the "
                "camera is enabled in the device tree, and that "
                "`gst-launch-1.0 nvarguscamerasrc ! ...` works standalone "
                "before debugging this driver further.",
                self._sensor_id,
            )
            self._cap.release()
            self._cap = None
            return False

        self.actual_width = self._width
        self.actual_height = self._height
        logger.info(
            "sensor-id=%d: opened at %dx%d @ %d fps via nvarguscamerasrc.",
            self._sensor_id, self._width, self._height, self._fps,
        )
        return True

    def capture(self) -> Optional[np.ndarray]:
        if self._cap is None:
            return None

        try:
            success, frame = self._cap.read()
        except cv2.error:
            logger.exception(
                "sensor-id=%d: cv2 raised during read() — treating as "
                "dropped frame.", self._sensor_id,
            )
            return None

        if not success or frame is None:
            return None

        return frame

    def release(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None

    def is_alive(self) -> bool:
        if self._cap is None:
            return False
        try:
            return self._cap.isOpened()
        except cv2.error:
            return False
