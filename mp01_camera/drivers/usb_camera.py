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


def _resolve_device_index_by_name(
    name_match: str, fallback_index: int,
) -> Tuple[int, bool]:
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

    Returns `(fallback_index, True)` unchanged if `name_match` is empty
    — the operator never asked for name-based identity confirmation, so
    a plain index is exactly what was requested, not a degraded
    fallback. Returns `(fallback_index, False)` if `name_match` is set
    but no device's name matches it, so a caller that cares about
    device identity (e.g. after a hardware disconnect mid-run) can tell
    "the requested camera genuinely could not be found, this may be a
    different physical device" apart from "no name check was ever
    requested" — both used to collapse into the same plain int, which
    is exactly what let a reconnect silently latch onto the wrong
    physical camera with no distinguishing signal.
    """
    if not name_match:
        return fallback_index, True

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
            return index, True

    logger.warning(
        "device_name_match='%s' configured but no /dev/video* device "
        "matched it — falling back to configured device_index=%d. The "
        "resulting rig may be a DIFFERENT physical camera than intended "
        "(surfaced as identity_confirmed=False in /diagnostics).",
        name_match, fallback_index,
    )
    return fallback_index, False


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

        # True unless `device_name_match` was configured but no device's
        # kernel-reported name matched it on the most recent open — see
        # `_resolve_device_index_by_name`. StereoCamera surfaces this on
        # CameraStatus.identity_confirmed so a reconnect that falls back
        # to a *different* physical camera is distinguishable from one
        # that reopened the originally intended device.
        self.device_name_match_confirmed: bool = True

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
        # A buffer of 1 was tried first (maximally shallow, to avoid a
        # transient downstream stall ever playing back as a burst of
        # increasingly stale frames) but measured live against this
        # camera it exactly HALVES achievable throughput: with
        # BUFFERSIZE=1, capture and V4L2 buffer readout can't overlap,
        # so every read() serializes a full capture-then-drain cycle —
        # negotiated 60fps only ever sustained ~30fps
        # (scripts/benchmark_capture_publish.py, bufsize=1 vs bufsize=2
        # comparison). BUFFERSIZE=2 lets the driver capture the next
        # frame while the previous one is being read out, restoring the
        # full negotiated rate, at the cost of at most one extra frame
        # (~1/fps seconds) of possible staleness under a downstream
        # stall — negligible next to doubling sustained throughput.
        self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)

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
            device_index, matched = _resolve_device_index_by_name(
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
                self.device_name_match_confirmed = matched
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
