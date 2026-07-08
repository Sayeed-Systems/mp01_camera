"""
USB camera driver for MP-01.

Implements CameraInterface using OpenCV V4L2 backend.
"""

import glob
import logging
import time
from typing import Optional, Tuple

import cv2
import numpy as np

from mp01_camera.camera_interfaces.camera_interface import CameraInterface

logger = logging.getLogger(__name__)

_V4L2_NAME_GLOB = "/sys/class/video4linux/video*/name"


def _video_index_from_name_path(path: str) -> int:
    try:
        return int(path.split("video4linux/video")[1].split("/")[0])
    except (IndexError, ValueError):
        return 1_000_000


def _resolve_device_index_by_name(name_match: str, fallback_index: int) -> int:
    """
    Find the /dev/videoN whose kernel-reported name contains `name_match`.

    A plain numeric `device_index` in config is a raw USB enumeration
    order, which is not guaranteed stable: plugging in another UVC
    device first, a hub renumbering after reboot, or a cable moved to a
    different port can all silently shift which physical camera ends up
    at a given index. `/sys/class/video4linux/videoN/name` is exposed by
    the kernel driver itself (no udev required, so this works even in a
    minimal container), and lets us find the *right* camera by its
    descriptive name instead of trusting index stability.

    Returns `fallback_index` unchanged if `name_match` is empty, or if
    no device's name matches it — this makes the feature purely
    additive: existing configs using only `device_index` are unaffected.
    """
    if not name_match:
        return fallback_index

    for path in sorted(glob.glob(_V4L2_NAME_GLOB), key=_video_index_from_name_path):
        try:
            with open(path) as f:
                device_name = f.read().strip()
        except OSError:
            continue

        if name_match.lower() in device_name.lower():
            try:
                index = int(path.split("video4linux/video")[1].split("/")[0])
            except (IndexError, ValueError):
                continue

            if index != fallback_index:
                logger.info(
                    "Resolved device_name_match='%s' to /dev/video%d "
                    "(configured device_index was %d) — using the matched "
                    "index.",
                    name_match, index, fallback_index,
                )
            return index

    logger.warning(
        "device_name_match='%s' configured but no /dev/video* device "
        "matched it — falling back to configured device_index=%d.",
        name_match, fallback_index,
    )
    return fallback_index


class USBCamera(CameraInterface):

    def __init__(
        self,
        device_index: int,
        width: int,
        height: int,
        fps: int,
        open_retry_attempts: int = 3,
        open_retry_delay_s: float = 0.5,
        device_name_match: str = "",
    ):
        """
        Construct a USB camera driver.

        Parameters
        ----------
        device_index : int
            `/dev/videoN` index to use. Treated as a fallback if
            `device_name_match` is set and a matching device is found.
        width : int
            Requested capture width in pixels.
        height : int
            Requested capture height in pixels.
        fps : int
            Requested capture frame rate.
        open_retry_attempts : int
            Number of times to attempt opening the device before
            giving up (absorbs a device transiently held by a
            just-exited process).
        open_retry_delay_s : float
            Delay between open retry attempts, in seconds.
        device_name_match : str
            Optional substring to match against the kernel-reported
            device name (see `_resolve_device_index_by_name`). Empty
            disables name-based resolution entirely (default).

        """
        self._device_index = device_index
        self._requested_width = width
        self._requested_height = height
        self._requested_fps = fps
        self._open_retry_attempts = max(1, open_retry_attempts)
        self._open_retry_delay_s = open_retry_delay_s
        self._device_name_match = device_name_match

        self._cap: Optional[cv2.VideoCapture] = None

        # Actual values negotiated with the camera — may differ from requested.
        self.actual_width: int = 0
        self.actual_height: int = 0
        self.actual_fps: float = 0.0

    def initialize(self) -> bool:
        if not self._open_with_retry():
            return False

        # Request MJPG before setting resolution/fps.
        # MJPG unlocks higher frame rates from UVC cameras — e.g. the 3D
        # Global Shutter Camera supports 1280x480 @ 120fps in MJPG vs 15fps
        # in YUYV. OpenCV decodes MJPG transparently into BGR frames.
        self._cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._requested_width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._requested_height)
        self._cap.set(cv2.CAP_PROP_FPS, self._requested_fps)
        # Keep the V4L2 internal buffer as shallow as possible (driver-
        # dependent — not every V4L2 backend honors this) so a transient
        # stall anywhere downstream (a slow subscriber, a GC pause, CPU
        # contention on constrained hardware) can never cause frames to
        # queue up and then play back as a burst of increasingly stale
        # ones — the perceived "stutter" that produces. We always want
        # the newest frame, never a backlog.
        self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # Read back what the camera actually negotiated.
        self.actual_width = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.actual_height = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.actual_fps = self._cap.get(cv2.CAP_PROP_FPS)

        if self.actual_width == 0 or self.actual_height == 0:
            logger.error(
                "/dev/video%d: negotiated a zero-size frame (%dx%d) — "
                "device is unusable.",
                self._device_index, self.actual_width, self.actual_height,
            )
            self._cap.release()
            self._cap = None
            return False

        resolution_mismatch = (
            self.actual_width != self._requested_width
            or self.actual_height != self._requested_height
        )
        if resolution_mismatch:
            # Mismatched resolution is a warning, not a failure — the driver
            # will capture at actual_width x actual_height and StereoCamera
            # will split at the real midpoint. Log for the operator.
            logger.warning(
                "/dev/video%d: requested %dx%d but camera negotiated %dx%d. "
                "Splits will use actual dimensions.",
                self._device_index,
                self._requested_width, self._requested_height,
                self.actual_width, self.actual_height,
            )

        # A silent codec fallback (e.g. MJPG rejected, camera drops back to
        # YUYV) often shows up as a large fps shortfall rather than an
        # outright failure — the device still opens and streams, just far
        # slower than commanded. That's a serious, easy-to-miss regression
        # for a perception feed and deserves a WARNING, not just an INFO
        # line an operator has to go looking for.
        fps_shortfall = (
            self._requested_fps > 0
            and self.actual_fps < 0.8 * self._requested_fps
        )
        if fps_shortfall:
            logger.warning(
                "/dev/video%d: requested %d fps but camera negotiated only "
                "%.1f fps — likely a codec fallback (e.g. MJPG rejected, "
                "camera dropped to YUYV). Verify the requested resolution "
                "is actually supported at this fps in MJPG mode.",
                self._device_index, self._requested_fps, self.actual_fps,
            )

        logger.info(
            "/dev/video%d: opened at %dx%d @ %.1f fps (requested %d fps).",
            self._device_index, self.actual_width, self.actual_height,
            self.actual_fps, self._requested_fps,
        )

        return True

    def _open_with_retry(self) -> bool:
        """
        Open the device, retrying with a short delay if it's briefly busy.

        A device just released by an exiting process (e.g. a previous
        `camera_node` run that was cleanly Ctrl-C'd) can take a short
        moment for the kernel/USB stack to actually mark it free again —
        immediately relaunching can otherwise lose that race and report
        "already in use" even though nothing is really still holding it.
        Retrying a couple of times, briefly, absorbs that race silently
        in the common case.

        If `device_name_match` is configured, the target index is
        re-resolved on every attempt (not just once at construction) so
        a USB replug/re-enumeration happening during the retry window is
        still picked up correctly.

        A `cv2.error` raised during open is a different failure class
        (not "briefly busy") and is not retried.
        """
        for attempt in range(1, self._open_retry_attempts + 1):
            device_index = _resolve_device_index_by_name(
                self._device_name_match, self._device_index
            )

            try:
                self._cap = cv2.VideoCapture(device_index, cv2.CAP_V4L2)
            except cv2.error:
                logger.exception(
                    "/dev/video%d: cv2.VideoCapture raised during open.",
                    device_index,
                )
                self._cap = None
                return False

            if self._cap.isOpened():
                self._device_index = device_index
                return True

            self._cap.release()
            self._cap = None

            if attempt < self._open_retry_attempts:
                logger.warning(
                    "/dev/video%d: open attempt %d/%d failed — device may "
                    "still be held by a just-exited process. Retrying in "
                    "%.1fs.",
                    device_index, attempt, self._open_retry_attempts,
                    self._open_retry_delay_s,
                )
                time.sleep(self._open_retry_delay_s)

        logger.error(
            "/dev/video%d: device did not open after %d attempt(s). If "
            "this device was recently used by another process — e.g. a "
            "previous camera_node run suspended with Ctrl-Z instead of "
            "terminated with Ctrl-C, or killed abruptly — find and stop "
            "it: `ps aux | grep camera_node` then `kill -9 <pid>` (or "
            "`fg` then Ctrl-C if it was only suspended). Otherwise check "
            "the device is present and you have permission to access it.",
            device_index, self._open_retry_attempts,
        )
        return False

    def capture(self) -> Optional[np.ndarray]:
        if self._cap is None:
            return None

        try:
            success, frame = self._cap.read()
        except cv2.error:
            logger.exception(
                "/dev/video%d: cv2 raised during read() — treating as dropped frame.",
                self._device_index,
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

    @property
    def resolution(self) -> Tuple[int, int]:
        """Return the actual negotiated width and height."""
        return self.actual_width, self.actual_height
