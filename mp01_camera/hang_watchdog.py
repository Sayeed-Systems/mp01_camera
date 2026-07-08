"""
Pure hang-detection logic for the camera_node capture watchdog.

Kept separate from CameraNode (and therefore rclpy-free) so the actual
"has this rig been stuck long enough to act on" decision is unit
testable without spinning up a ROS node.

Why the node terminates instead of forcing the driver open
------------------------------------------------------------
A blocked `capture()` call (a wedged USB/V4L2 read) cannot be safely
interrupted from another thread — the previous design called
`driver.release()` from the watchdog timer while the capture thread
was still blocked inside `driver.capture()` on the very same
`cv2.VideoCapture`, which is a genuine data race at the native layer:
undefined behavior, up to and including crashing the whole process
instead of just the one hung rig. Python cannot forcibly cancel a
blocked native syscall, so the only deterministic, safe recovery is to
not touch the driver from this thread at all: terminate the process
outright and let an external supervisor (ros2 launch `respawn=True`,
or a systemd unit with `Restart=always`) bring up a clean one. See
`camera_node.py::CameraNode._on_hang_watchdog_timer` and the launch
files' `respawn` settings.
"""

from typing import Dict, List


def find_newly_hung_rigs(
    in_flight: Dict[str, float],
    now: float,
    timeout_s: float,
    already_handled: set,
) -> List[str]:
    """
    Return rig names whose in-flight capture() has exceeded `timeout_s`.

    A rig already present in `already_handled` is skipped — it was
    already reported on a previous tick and is (by design) about to
    take the whole process down, so there is nothing further to do for
    it here.

    Parameters
    ----------
    in_flight : dict
        Rig name -> monotonic time its current `capture()` call
        started, for every rig whose capture is still in progress.
    now : float
        Current `time.monotonic()` value.
    timeout_s : float
        How long a capture may be in flight before it's considered hung.
    already_handled : set
        Rig names already reported as hung on a previous tick.

    Returns
    -------
    list of rig names newly detected as hung, in no particular order.

    """
    return [
        name
        for name, started_at in in_flight.items()
        if (now - started_at) >= timeout_s and name not in already_handled
    ]
