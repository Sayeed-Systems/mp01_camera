"""
Canonical camera status model for MP-01.

Represents the health and operational state of a camera rig.
This model is shared between CameraManager, StereoCamera,
Diagnostics, Logging, and future monitoring systems.
"""

from dataclasses import dataclass, field
import time


@dataclass(slots=True)
class CameraStatus:
    """Operational status of a camera."""

    # Camera Identification
    camera_name: str
    interface: str

    # Connection State
    connected: bool = False
    initialized: bool = False
    streaming: bool = False

    # Frame Statistics
    frame_count: int = 0
    dropped_frames: int = 0

    # Performance
    fps: float = 0.0
    latency_ms: float = 0.0

    # Health
    healthy: bool = True
    last_error: str = ""

    # True unless the driver could not confirm this is the physically
    # intended device (e.g. a USB device_name_match configured but no
    # longer found, falling back to a plain device_index that may now
    # point at a different camera). Drivers with no such concept (CSI,
    # dataset, rosbag) leave this at the default True.
    identity_confirmed: bool = True

    # Timing
    startup_time: float = field(default_factory=time.time)
    last_frame_timestamp: float = 0.0

    @property
    def uptime(self) -> float:
        """Return the number of seconds the camera has been running."""
        return time.time() - self.startup_time

    @property
    def success_rate(self) -> float:
        """Return the percentage of successfully captured frames."""
        total = self.frame_count + self.dropped_frames

        if total == 0:
            return 100.0

        return (self.frame_count / total) * 100.0

    @property
    def operational(self) -> bool:
        """Return True if the camera is fully operational."""
        return (
            self.connected
            and self.initialized
            and self.streaming
            and self.healthy
        )

    def reset_statistics(self) -> None:
        """Reset runtime statistics while preserving camera state."""
        self.frame_count = 0
        self.dropped_frames = 0
        self.fps = 0.0
        self.latency_ms = 0.0
