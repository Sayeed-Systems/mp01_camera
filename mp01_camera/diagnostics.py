"""
Camera diagnostics for MP-01.

Tracks per-camera health metrics using a sliding time window.
Designed to be called by the ROS node after each publish cycle.

Responsibilities
----------------
- Measure sustained FPS over a configurable time window.
- Count frame drops per camera.
- Report a health snapshot for all registered cameras.

Does NOT
---------
- Know about ROS topics or messages.
- Know about camera hardware.
- Perform image processing.

Thread safety
-------------
`record_frame()` / `record_drop()` are called from a rig's capture
thread; `measured_fps` / `summary()` are typically called from the ROS
timer thread. `_CameraHealth` guards its deque and drop counter with a
lock so the timer thread's prune-then-read can't interleave unsafely
with a capture thread's concurrent append.

`Diagnostics.register_camera()` is only ever called during node
startup, before any capture thread exists (see camera_node.py's
construction order), so the outer `_cameras` dict itself needs no lock:
by the time multiple threads are running, it is read-only.
"""

import threading
import time
from collections import deque
from typing import Dict


class _CameraHealth:
    """Tracks health metrics for one camera over a sliding window."""

    _WINDOW_SECONDS = 5.0

    def __init__(self, camera_name: str):
        self.camera_name = camera_name
        self._lock = threading.Lock()
        self._frame_timestamps: deque = deque()
        self._drop_count: int = 0

    def record_frame(self) -> None:
        now = time.monotonic()
        with self._lock:
            self._frame_timestamps.append(now)
            self._prune(now)

    def record_drop(self) -> None:
        with self._lock:
            self._drop_count += 1

    @property
    def measured_fps(self) -> float:
        now = time.monotonic()
        with self._lock:
            self._prune(now)
            n = len(self._frame_timestamps)
            if n < 2:
                return 0.0
            elapsed = self._frame_timestamps[-1] - self._frame_timestamps[0]
            return (n - 1) / elapsed if elapsed > 0.0 else 0.0

    @property
    def total_drops(self) -> int:
        with self._lock:
            return self._drop_count

    def _prune(self, now: float) -> None:
        """Must be called while holding `self._lock`."""
        cutoff = now - self._WINDOW_SECONDS
        while self._frame_timestamps and self._frame_timestamps[0] < cutoff:
            self._frame_timestamps.popleft()


class Diagnostics:
    """
    Aggregated health monitor for all active cameras.

    Register each camera before the capture loop starts, then call
    record_frame() / record_drop() on every publish cycle.
    """

    def __init__(self):
        self._cameras: Dict[str, _CameraHealth] = {}

    def register_camera(self, camera_name: str) -> None:
        if camera_name not in self._cameras:
            self._cameras[camera_name] = _CameraHealth(camera_name)

    def record_frame(self, camera_name: str) -> None:
        if camera_name in self._cameras:
            self._cameras[camera_name].record_frame()

    def record_drop(self, camera_name: str) -> None:
        if camera_name in self._cameras:
            self._cameras[camera_name].record_drop()

    def get_fps(self, camera_name: str) -> float:
        if camera_name in self._cameras:
            return self._cameras[camera_name].measured_fps
        return 0.0

    def is_healthy(self, camera_name: str, min_fps: float = 1.0) -> bool:
        return self.get_fps(camera_name) >= min_fps

    def summary(self) -> Dict[str, dict]:
        """
        Returns a snapshot of health metrics for all registered cameras.
        """
        return {
            name: {
                "fps": health.measured_fps,
                "total_drops": health.total_drops,
            }
            for name, health in self._cameras.items()
        }

    def camera_names(self) -> list:
        return list(self._cameras.keys())
