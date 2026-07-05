"""
Stereo camera abstraction for MP-01.

Represents one stereo camera rig regardless of the underlying
hardware interface (USB, CSI, Dataset, ROSBag).

Responsibilities
----------------
- Own one camera driver.
- Acquire and normalize stereo frames.
- Return StereoFrame objects.
- Maintain CameraStatus with live FPS and latency metrics.
- Hold optional StereoCalibration.

Does NOT
---------
- Publish ROS topics.
- Know about TF frame IDs or topic namespaces.
- Compute disparity, depth, or rectification.
- Run any perception algorithm.

Thread safety
-------------
`capture()` runs on this rig's dedicated capture thread and mutates
`self._status`. `get_status()` may be called from any other thread
(a future diagnostics service, a health-check endpoint, tests). Every
read or write of `self._status` holds `self._status_lock`, and
`get_status()` returns a shallow copy taken under that lock so callers
get an internally-consistent snapshot without holding the lock
themselves. `self._frame_counter` / `self._last_capture_mono` are only
ever touched by `capture()` itself (single-writer), so they don't need
the lock.
"""

import copy
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from mp01_camera.camera_interfaces.camera_interface import CameraInterface
from mp01_camera.camera_types import SplitMode
from mp01_camera.calibration.stereo_calibration import StereoCalibration
from mp01_camera.models.stereo_frame import StereoFrame
from mp01_camera.models.camera_status import CameraStatus


@dataclass(slots=True)
class StereoCameraConfig:
    """
    Domain configuration for one stereo camera rig.

    Contains only hardware and acquisition concerns.
    Publishing concerns (frame IDs, topic namespaces) belong in ImagePublisher.
    """

    name: str
    split_mode: SplitMode = SplitMode.HORIZONTAL


class StereoCamera:
    """
    Represents one stereo camera rig.
    """

    # Smoothing factor for the exponential moving-average FPS estimate.
    _FPS_ALPHA = 0.1

    def __init__(
        self,
        config: StereoCameraConfig,
        driver: CameraInterface,
        calibration: Optional[StereoCalibration] = None,
    ):
        self._config = config
        self._driver = driver
        self._calibration = calibration

        self._frame_counter: int = 0
        self._last_capture_mono: float = 0.0

        self._status_lock = threading.Lock()
        self._status = CameraStatus(
            camera_name=config.name,
            interface=driver.__class__.__name__,
        )

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def initialize(self) -> bool:
        success = self._driver.initialize()

        with self._status_lock:
            self._status.connected = success
            self._status.initialized = success
            self._status.streaming = success
            self._status.healthy = success

        return success

    def release(self) -> None:
        self._driver.release()

        with self._status_lock:
            self._status.streaming = False
            self._status.connected = False
            self._status.initialized = False

    # ------------------------------------------------------------------
    # Calibration
    # ------------------------------------------------------------------

    def set_calibration(self, calibration: StereoCalibration) -> None:
        self._calibration = calibration

    def get_calibration(self) -> Optional[StereoCalibration]:
        return self._calibration

    # ------------------------------------------------------------------
    # Capture
    # ------------------------------------------------------------------

    def capture(self) -> Optional[StereoFrame]:
        capture_start = time.monotonic()

        frame = self._driver.capture()

        if frame is None:
            with self._status_lock:
                self._status.dropped_frames += 1
            return None

        stereo_pair = self._normalize(frame)

        if stereo_pair is None:
            with self._status_lock:
                self._status.dropped_frames += 1
            return None

        left_image, right_image = stereo_pair
        now_wall = time.time()
        now_mono = time.monotonic()

        self._update_metrics(capture_start, now_mono)

        self._frame_counter += 1
        with self._status_lock:
            self._status.frame_count += 1
            self._status.last_frame_timestamp = now_wall

        return StereoFrame(
            camera_name=self._config.name,
            left_image=left_image,
            right_image=right_image,
            frame_id=self._frame_counter,
            timestamp=now_wall,
        )

    # ------------------------------------------------------------------
    # Status
    # ------------------------------------------------------------------

    def is_alive(self) -> bool:
        return self._driver.is_alive()

    def get_status(self) -> CameraStatus:
        alive = self._driver.is_alive()
        with self._status_lock:
            self._status.connected = alive
            return copy.copy(self._status)

    def get_camera_name(self) -> str:
        return self._config.name

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _normalize(
        self,
        frame,
    ) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        # Driver already supplies a (left, right) tuple
        if isinstance(frame, tuple):
            if len(frame) == 2:
                return frame[0], frame[1]
            return None

        if not isinstance(frame, np.ndarray) or frame.ndim < 2:
            return None

        # Side-by-side stereo: split horizontally at the midpoint
        if self._config.split_mode == SplitMode.HORIZONTAL:
            mid = frame.shape[1] // 2
            return frame[:, :mid], frame[:, mid:]

        # Top-bottom stereo: split vertically at the midpoint
        if self._config.split_mode == SplitMode.VERTICAL:
            mid = frame.shape[0] // 2
            return frame[:mid], frame[mid:]

        return None

    def _update_metrics(self, capture_start: float, now_mono: float) -> None:
        latency_ms = (now_mono - capture_start) * 1000.0

        instant_fps = None
        if self._last_capture_mono > 0.0:
            elapsed = now_mono - self._last_capture_mono
            if elapsed > 0.0:
                instant_fps = 1.0 / elapsed

        with self._status_lock:
            self._status.latency_ms = latency_ms
            if instant_fps is not None:
                self._status.fps = (
                    (1.0 - self._FPS_ALPHA) * self._status.fps
                    + self._FPS_ALPHA * instant_fps
                )

        self._last_capture_mono = now_mono
