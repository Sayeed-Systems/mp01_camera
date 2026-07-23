"""
Conversion from CameraStatus to diagnostic_msgs/DiagnosticArray.

Responsibilities
----------------
- Turn the domain-layer CameraStatus snapshot each rig already
  maintains into a standard ROS diagnostic_msgs/DiagnosticArray.

Does NOT
---------
- Own a publisher, a clock, or a node — kept as a pure function so the
  OK/WARN/ERROR classification logic can be tested without spinning up
  rclpy.

Why this exists
----------------
Before this module, CameraStatus (uptime, success_rate, healthy,
last_error, fps, ...) was fully modeled but never surfaced past a
10-second text log line — nothing outside this process could tell
"camera subsystem is degraded" from "camera subsystem is fine" without
scraping logs. A flight-mode manager (or any other node) that needs to
react to a dead or degraded camera rig needs a machine-readable signal,
which is exactly what diagnostic_msgs/DiagnosticArray on /diagnostics
is for.
"""

from typing import Dict

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from mp01_camera.models.camera_status import CameraStatus

# Below this success rate (with at least one frame attempted), a rig is
# considered degraded even if technically still "operational" — enough
# drops eventually matter to a perception consumer even without a full
# disconnect.
_WARN_SUCCESS_RATE = 95.0


def camera_status_to_diagnostic_status(name: str, status: CameraStatus) -> DiagnosticStatus:
    """Classify one rig's CameraStatus into a single DiagnosticStatus."""
    diag = DiagnosticStatus()
    diag.name = f"mp01_camera: {name}"
    diag.hardware_id = name

    total_attempts = status.frame_count + status.dropped_frames

    if not status.operational:
        diag.level = DiagnosticStatus.ERROR
        diag.message = status.last_error or "rig not operational"
    elif total_attempts > 0 and status.success_rate < _WARN_SUCCESS_RATE:
        diag.level = DiagnosticStatus.WARN
        diag.message = (
            f"degraded: success_rate={status.success_rate:.1f}% "
            f"(last_error={status.last_error or 'n/a'})"
        )
    elif total_attempts == 0:
        diag.level = DiagnosticStatus.WARN
        diag.message = "operational but no frames captured yet"
    elif not status.identity_confirmed:
        # The rig is genuinely streaming valid frames — this is
        # deliberately WARN, not ERROR — but a device_name_match fallback
        # means the camera behind this rig name may not be the physical
        # camera the operator/calibration file expects (see
        # usb_camera.py's _resolve_device_index_by_name). A downstream
        # consumer trusting "operational" alone would otherwise have no
        # way to detect this without independently cross-checking
        # CameraInfo/Image dimensions.
        diag.level = DiagnosticStatus.WARN
        diag.message = (
            "operational, but camera identity unconfirmed: "
            "device_name_match found no matching hardware and a "
            "fallback device_index is in use — this may be a different "
            "physical camera than configured"
        )
    else:
        diag.level = DiagnosticStatus.OK
        diag.message = "operational"

    diag.values = [
        KeyValue(key="connected", value=str(status.connected)),
        KeyValue(key="initialized", value=str(status.initialized)),
        KeyValue(key="streaming", value=str(status.streaming)),
        KeyValue(key="healthy", value=str(status.healthy)),
        KeyValue(key="identity_confirmed", value=str(status.identity_confirmed)),
        KeyValue(key="fps", value=f"{status.fps:.2f}"),
        KeyValue(key="latency_ms", value=f"{status.latency_ms:.2f}"),
        KeyValue(key="frame_count", value=str(status.frame_count)),
        KeyValue(key="dropped_frames", value=str(status.dropped_frames)),
        KeyValue(key="success_rate", value=f"{status.success_rate:.2f}"),
        KeyValue(key="uptime_s", value=f"{status.uptime:.1f}"),
        KeyValue(key="last_error", value=status.last_error),
        KeyValue(key="interface", value=status.interface),
    ]
    return diag


def build_diagnostic_array(statuses: Dict[str, CameraStatus]) -> DiagnosticArray:
    """
    Build a DiagnosticArray from a mapping of rig name to CameraStatus.

    The caller (a ROS node) is expected to set `.header.stamp` before
    publishing — that's genuinely "time of publish", unlike an image's
    capture timestamp, since a diagnostic snapshot describes state as
    of when it was produced.
    """
    array = DiagnosticArray()
    array.status = [
        camera_status_to_diagnostic_status(name, status)
        for name, status in statuses.items()
    ]
    return array
