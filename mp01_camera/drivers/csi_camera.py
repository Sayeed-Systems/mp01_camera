"""
CSI camera driver for MP-01.

Implements CameraInterface for CSI cameras on NVIDIA Jetson platforms
via GStreamer (nvarguscamerasrc). Requires Jetson hardware and the
NVIDIA multimedia stack. Raises NotImplementedError until activated.
"""

from typing import Optional

import numpy as np

from mp01_camera.camera_interfaces.camera_interface import CameraInterface


class CSICamera(CameraInterface):
    """
    CSI camera driver for NVIDIA Jetson platforms.

    Constructor parameters
    ----------------------
    sensor_id : int
        Camera sensor index on the CSI bus (0, 1, …).
    width : int
        Requested capture width in pixels.
    height : int
        Requested capture height in pixels.
    fps : int
        Requested capture frame rate.
    """

    def __init__(
        self,
        sensor_id: int,
        width: int,
        height: int,
        fps: int,
    ):
        self._sensor_id = sensor_id
        self._width = width
        self._height = height
        self._fps = fps
        self._cap = None

    def initialize(self) -> bool:
        raise NotImplementedError(
            "CSICamera requires a Jetson platform with GStreamer "
            "and nvarguscamerasrc support. This driver is not yet activated."
        )

    def capture(self) -> Optional[np.ndarray]:
        raise NotImplementedError("CSICamera is not initialized.")

    def release(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None

    def is_alive(self) -> bool:
        return self._cap is not None and self._cap.isOpened()
