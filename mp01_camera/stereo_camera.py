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
(the diagnostics timer, the hang watchdog, tests). Every read or write
of `self._status` holds `self._status_lock`, and `get_status()` returns
a shallow copy taken under that lock so callers get an internally
consistent snapshot without holding the lock themselves.
`self._frame_counter` / `self._last_capture_mono` are only ever touched
by `capture()` itself (single-writer), so they don't need the lock.

`self._driver` is a different matter: `initialize()`, `capture()`,
`release()`, and `is_alive()` all eventually call into the same
underlying OS handle (e.g. a `cv2.VideoCapture`), which is not safe to
touch from two threads at once — concurrently calling `release()` on
one thread while `capture()` is blocked inside a read on another is
undefined behavior at the native layer, not something a Python
try/except can guarantee catching. `self._driver_lock` serializes every
call into `self._driver` so that can never happen. For `initialize()`,
`release()`, and the standalone `is_alive()`, a call that arrives while
`capture()` is blocked (e.g. a stalled USB read) will itself block
until that call returns — see `camera_node.py`'s hang watchdog for why
a blocked driver call is handled by terminating the process rather
than trying to force it open from here.

`get_status()` is the deliberate exception: it takes `_driver_lock`
non-blocking. It is the one call into this lock made from threads that
must never be allowed to stall — the diagnostics timer and the hang
watchdog's own pre-terminate diagnostic publish — so on contention it
reports the last-known status rather than blocking. Making it block
like the others would let a genuine driver hang silently prevent the
watchdog's `os._exit()` recovery from ever being reached, defeating
the reason that recovery path exists.
"""

import copy
import logging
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

logger = logging.getLogger(__name__)


@dataclass(slots=True)
class StereoCameraConfig:
    """
    Domain configuration for one stereo camera rig.

    Contains only hardware and acquisition concerns.
    Publishing concerns (frame IDs, topic namespaces) belong in
    ImagePublisher.
    """

    name: str
    split_mode: SplitMode = SplitMode.HORIZONTAL


class StereoCamera:
    """Represents one stereo camera rig."""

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
        self._driver_lock = threading.Lock()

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
        with self._driver_lock:
            success = self._driver.initialize()
            # Not every driver has an identity-confirmation concept (only
            # USBCamera's device_name_match does today) — duck-typed via
            # getattr so CSI/dataset/rosbag drivers are unaffected and
            # simply report the safe default of "confirmed".
            identity_confirmed = getattr(
                self._driver, "device_name_match_confirmed", True
            )

        with self._status_lock:
            self._status.connected = success
            self._status.initialized = success
            self._status.streaming = success
            self._status.healthy = success
            self._status.identity_confirmed = identity_confirmed
            if not success:
                self._status.last_error = "driver failed to initialize"

        return success

    def release(self) -> None:
        with self._driver_lock:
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

        with self._driver_lock:
            frame = self._driver.capture()

        if frame is None:
            self._record_drop("driver returned no frame")
            return None

        stereo_pair = self._normalize(frame)

        if stereo_pair is None:
            self._record_drop("frame failed shape/format normalization")
            return None

        left_image, right_image = stereo_pair
        now_wall = time.time()
        now_mono = time.monotonic()

        stereo_frame = StereoFrame(
            camera_name=self._config.name,
            left_image=left_image,
            right_image=right_image,
            frame_id=self._frame_counter + 1,
            timestamp=now_wall,
        )

        if not stereo_frame.is_valid:
            self._record_drop(
                f"left/right shape mismatch: "
                f"{left_image.shape} vs {right_image.shape}"
            )
            return None

        self._update_metrics(capture_start, now_mono)

        self._frame_counter += 1
        with self._status_lock:
            self._status.frame_count += 1
            self._status.last_frame_timestamp = now_wall

        return stereo_frame

    def _record_drop(self, reason: str) -> None:
        with self._status_lock:
            self._status.dropped_frames += 1
            self._status.last_error = reason

    # ------------------------------------------------------------------
    # Status
    # ------------------------------------------------------------------

    def is_alive(self) -> bool:
        with self._driver_lock:
            return self._driver.is_alive()

    def get_status(self) -> CameraStatus:
        # Unlike is_alive() above, this must never block on
        # `_driver_lock`. `capture()` holds that lock for the full
        # duration of its call — including a genuine driver hang, a
        # wedged native read that never returns (see the module
        # docstring and hang_watchdog.py). A blocking acquire here would
        # let get_status() hang forever on a hung rig, which — since
        # both the diagnostics timer and the hang watchdog's own
        # pre-terminate diagnostic publish (camera_node.py) call this —
        # would silently prevent the watchdog's `os._exit()` recovery
        # from ever being reached. Take the lock only if it's
        # immediately available; on contention, report the last-known
        # status instead of blocking.
        if self._driver_lock.acquire(blocking=False):
            try:
                alive = self._driver.is_alive()
            finally:
                self._driver_lock.release()
            with self._status_lock:
                self._status.connected = alive
                return copy.copy(self._status)

        with self._status_lock:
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
        # Driver already supplies a (left, right) tuple.
        if isinstance(frame, tuple):
            if len(frame) == 2:
                return frame[0], frame[1]
            return None

        if not isinstance(frame, np.ndarray) or frame.ndim < 2:
            return None

        # Side-by-side stereo: split horizontally at the midpoint.
        if self._config.split_mode == SplitMode.HORIZONTAL:
            mid = frame.shape[1] // 2
            return frame[:, :mid], frame[:, mid:]

        # Top-bottom stereo: split vertically at the midpoint.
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
