"""
Camera manager for MP-01.

Owns the lifecycle of all configured stereo cameras.

Responsibilities
----------------
- Parse rig configuration.
- Construct drivers via CameraFactory.
- Construct StereoCamera instances.
- Load calibration into each rig when a calibration file is specified.
- Initialize, capture from, and shut down all rigs.
- Report per-rig CameraStatus.

Does NOT
---------
- Contain ROS code.
- Know about topic namespaces or TF frame IDs.
- Perform perception.

Thread safety
-------------
Each enabled rig gets its own capture thread (owned by the ROS layer),
and `reinitialize()` is called from that same per-rig thread when the
capture watchdog detects a stall. `self._cameras` is therefore mutated
from multiple threads (one per rig) plus read from whichever thread
calls `get_status()` / `get_camera()` / `capture_all()`. All access to
`self._cameras` goes through `self._lock`, which is held only around
the dict operation itself — never across a `_build_rig()` call, since
that performs (potentially slow) hardware I/O and must not serialize
across rigs or block readers.
"""

import logging
import threading
from typing import Dict, List, Optional

from mp01_camera.calibration.calibration_loader import CalibrationLoader
from mp01_camera.camera_types import SplitMode
from mp01_camera.drivers.camera_factory import CameraFactory
from mp01_camera.models.camera_status import CameraStatus
from mp01_camera.models.stereo_frame import StereoFrame
from mp01_camera.stereo_camera import StereoCamera, StereoCameraConfig

logger = logging.getLogger(__name__)


class CameraManager:
    """Manages all stereo camera rigs configured for MP-01."""

    def __init__(
        self,
        config: dict,
        calibration_loader: Optional[CalibrationLoader] = None,
    ):
        """
        Construct a camera manager.

        Parameters
        ----------
        config : dict
            Parsed `stereo_rigs` configuration tree.
        calibration_loader : CalibrationLoader | None
            Injected loader, primarily so tests can substitute a fake
            without patching this module's import. A default instance
            is constructed if omitted.

        """
        self._config = config
        self._cameras: Dict[str, StereoCamera] = {}
        self._calibration_loader = calibration_loader or CalibrationLoader()
        self._lock = threading.Lock()

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def initialize(self) -> bool:
        """
        Initialize all enabled stereo rigs.

        A rig that fails to initialize is excluded from subsequent
        capture calls but does not prevent other rigs from starting.

        Returns
        -------
        bool
            True if at least one rig initialized successfully.

        """
        stereo_rigs = self._config.get("stereo_rigs", {})
        success_count = 0

        for name, rig_config in stereo_rigs.items():
            if not rig_config.get("enabled", False):
                continue

            stereo_camera = self._build_rig(name, rig_config)
            if stereo_camera is not None:
                with self._lock:
                    self._cameras[name] = stereo_camera
                success_count += 1

        return success_count > 0

    def reinitialize(self, name: str) -> bool:
        """
        Rebuild and reinitialize a single rig from its original configuration.

        Used by the capture watchdog to recover from a dropped or hung
        device (e.g. USB disconnect/re-enumeration) without restarting
        the whole node. The stale camera instance, if any, is released
        first.

        Parameters
        ----------
        name : str
            Rig name as it appears in the ``stereo_rigs`` configuration.

        Returns
        -------
        bool
            True if the rig was rebuilt and initialized successfully.

        """
        stereo_rigs = self._config.get("stereo_rigs", {})
        rig_config = stereo_rigs.get(name)
        if rig_config is None:
            logger.error("reinitialize: unknown rig '%s'", name)
            return False

        with self._lock:
            stale = self._cameras.pop(name, None)

        if stale is not None:
            try:
                stale.release()
            except Exception:
                logger.exception("Error releasing stale camera '%s'", name)

        stereo_camera = self._build_rig(name, rig_config)
        if stereo_camera is None:
            return False

        with self._lock:
            self._cameras[name] = stereo_camera
        return True

    def _build_rig(self, name: str, rig_config: dict) -> Optional[StereoCamera]:
        """Construct, calibrate, and initialize one rig; return None on failure."""
        self._warn_if_unsafe_for_production(name, rig_config)

        try:
            driver = CameraFactory.create_driver(
                interface=rig_config.get("interface", "usb"),
                driver_config=rig_config,
            )

            stereo_config = StereoCameraConfig(
                name=name,
                split_mode=SplitMode(
                    rig_config.get("split_mode", "horizontal")
                ),
            )

            stereo_camera = StereoCamera(
                config=stereo_config,
                driver=driver,
            )

            calibration_file = rig_config.get("calibration_file", "")
            if calibration_file:
                calibration = self._calibration_loader.load(calibration_file)
                if calibration is not None:
                    stereo_camera.set_calibration(calibration)
                else:
                    logger.warning(
                        "Rig '%s': calibration file '%s' could not be loaded — "
                        "continuing without calibration (no camera_info will publish).",
                        name, calibration_file,
                    )

            if not stereo_camera.initialize():
                logger.error(
                    "Rig '%s': driver failed to initialize (interface=%s).",
                    name, rig_config.get("interface", "usb"),
                )
                return None

            return stereo_camera

        except Exception:
            logger.exception(
                "Rig '%s': unexpected error while building camera "
                "(interface=%s) — rig will be skipped.",
                name, rig_config.get("interface", "usb"),
            )
            return None

    @staticmethod
    def _warn_if_unsafe_for_production(name: str, rig_config: dict) -> None:
        """
        Loudly flag configuration that is bench-safe but unsafe to fly with.

        These gaps should show up in every startup log instead of only
        being discovered during an incident.
        """
        if not rig_config.get("calibration_file", ""):
            logger.error(
                "Rig '%s' has no calibration_file configured — no "
                "camera_info will be published. Raw pixels with no "
                "intrinsics/baseline/rectification cannot be turned into "
                "geometry: stereo depth, rectification, and VIO cannot "
                "function on this rig until it is calibrated.",
                name,
            )

        interface = rig_config.get("interface", "usb")
        if interface == "usb" and not rig_config.get("device_name_match", ""):
            logger.warning(
                "Rig '%s' (interface=usb) has no device_name_match "
                "configured — it will rely on the raw device_index=%s, "
                "which is not guaranteed stable across a reboot, a USB "
                "hub renumeration, or another camera being plugged in "
                "first. Set device_name_match to the camera's kernel-"
                "reported name before relying on this rig in flight.",
                name, rig_config.get("device_index", "?"),
            )

    def shutdown(self) -> None:
        """Release all camera resources."""
        with self._lock:
            cameras = list(self._cameras.values())
            self._cameras.clear()

        for camera in cameras:
            camera.release()

    # ------------------------------------------------------------------
    # Capture
    # ------------------------------------------------------------------

    def capture_all(self) -> Dict[str, StereoFrame]:
        """
        Capture one frame from every active stereo rig.

        Rigs that drop a frame are omitted from the result.

        Returns
        -------
        dict
            Mapping of rig name to StereoFrame.

        """
        with self._lock:
            cameras = dict(self._cameras)

        frames: Dict[str, StereoFrame] = {}
        for name, camera in cameras.items():
            frame = camera.capture()
            if frame is not None:
                frames[name] = frame

        return frames

    # ------------------------------------------------------------------
    # Queries
    # ------------------------------------------------------------------

    def get_camera(self, name: str) -> Optional[StereoCamera]:
        with self._lock:
            return self._cameras.get(name)

    def get_enabled_cameras(self) -> List[str]:
        with self._lock:
            return list(self._cameras.keys())

    def get_status(self) -> Dict[str, CameraStatus]:
        with self._lock:
            cameras = dict(self._cameras)

        return {
            name: camera.get_status()
            for name, camera in cameras.items()
        }
