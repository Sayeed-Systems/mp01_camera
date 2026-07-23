"""
ROS2 camera node for MP-01.

Entry point for the camera subsystem. Owns all ROS plumbing.
All domain logic is delegated to CameraManager, StereoCamera,
ImagePublisher, and Diagnostics.

Responsibilities
----------------
- Load rig configuration directly from the YAML file.
- Initialize CameraManager.
- Create one ImagePublisher per active rig.
- Run one background capture thread per rig.
- Report diagnostics via the logger and a diagnostic_msgs/DiagnosticArray
  topic.
- Detect and recover from responsive failures (capture() returns None)
  in-process, and from unresponsive hangs (capture() never returns) by
  terminating the process for an external supervisor to restart —
  see `_on_hang_watchdog_timer` for why.

Does NOT
---------
- Contain domain logic.
- Contain camera hardware knowledge.
- Perform perception.
"""

import logging
import os
import signal
import threading
import time
from pathlib import Path
from typing import Dict, List

import yaml
import rclpy
import rclpy.executors
import rclpy.parameter
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node

from mp01_camera.camera_manager import CameraManager
from mp01_camera.diagnostics import Diagnostics
from mp01_camera.hang_watchdog import find_newly_hung_rigs
from mp01_camera.image_publisher import ImagePublisher
from mp01_camera.ros_diagnostics import build_diagnostic_array

# Domain modules (camera_manager, drivers/*) deliberately stay ROS-free and
# log through the standard `logging` module. This handler forwards those
# records into the node's ROS logger so they show up in `ros2 log` / the
# console like any other ROS log line, without leaking rclpy into the
# domain layer.
_DOMAIN_LOGGER_ROOT = "mp01_camera"


class _RosLoggingBridge(logging.Handler):
    """Forwards stdlib `logging` records to a ROS node's logger."""

    _LEVEL_MAP = {
        logging.DEBUG: "debug",
        logging.INFO: "info",
        logging.WARNING: "warning",
        logging.ERROR: "error",
        logging.CRITICAL: "fatal",
    }

    def __init__(self, node: Node):
        super().__init__()
        self._node = node

    def emit(self, record: logging.LogRecord) -> None:
        method_name = self._LEVEL_MAP.get(record.levelno, "info")
        try:
            message = self.format(record)
            getattr(self._node.get_logger(), method_name)(message)
        except Exception:
            # Never let a logging failure take down the capture thread.
            pass


class CameraNode(Node):

    _DIAGNOSTICS_PERIOD_S = 10.0

    # Watchdog: if a rig produces no successful frame for this long, treat
    # it as hung/disconnected and attempt to reopen the underlying device.
    # Tightened from an earlier 3.0s default — several seconds of blind
    # flight is a long way for a moving vehicle to travel on a perception
    # feed it thinks is still live. Overridable via the
    # `reconnect_after_s` parameter for deployments that need more
    # tolerance (e.g. a flaky bench USB hub).
    _RECONNECT_AFTER_S = 1.0
    _RECONNECT_BACKOFF_INITIAL_S = 1.0
    _RECONNECT_BACKOFF_MAX_S = 15.0

    # Hang supervisor: if a single capture() call has been in flight this
    # long, the driver is presumed stuck inside a blocking read (a real
    # V4L2/USB failure mode) rather than merely returning None quickly.
    # In that state the capture thread can't even reach the reconnect
    # logic above, because it's still blocked inside the call.
    #
    # A blocked native call cannot be safely interrupted from Python —
    # this used to call `camera.release()` from this timer while the
    # capture thread was still blocked inside `capture()` on the same
    # underlying `cv2.VideoCapture`, which is a data race at the native
    # layer (undefined behavior, not just "might not work"). Instead of
    # touching the driver at all, this timer now terminates the whole
    # process on a confirmed hang and relies on an external supervisor
    # (ros2 launch `respawn=True`, or a systemd unit with
    # `Restart=always`) to bring up a clean one — see hang_watchdog.py.
    _HANG_CHECK_PERIOD_S = 0.5
    _HANG_TIMEOUT_S = 2.0

    def __init__(self):
        super().__init__("camera_node")

        # Injectable so tests can observe "the node decided to terminate"
        # without actually killing the test process. Defaults to an
        # immediate, unconditional process exit — deliberately not
        # `sys.exit`, which only raises in the calling thread and would
        # leave `rclpy.spin()` (running on a different thread context)
        # unaffected.
        self._terminate = lambda code: os._exit(code)

        self._install_logging_bridge()

        self.declare_parameter("config_file", "")
        self.declare_parameter("reconnect_after_s", self._RECONNECT_AFTER_S)
        self.declare_parameter("hang_timeout_s", self._HANG_TIMEOUT_S)
        self.declare_parameter("hang_check_period_s", self._HANG_CHECK_PERIOD_S)
        self._reconnect_after_s = float(self.get_parameter("reconnect_after_s").value)
        self._hang_timeout_s = float(self.get_parameter("hang_timeout_s").value)
        hang_check_period_s = float(self.get_parameter("hang_check_period_s").value)

        config = self._load_config()
        self._resolve_calibration_paths(config)
        self._warn_if_udp_buffers_too_small(config)

        self._camera_manager = CameraManager(config)
        self._diagnostics = Diagnostics()
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, "/diagnostics", 10
        )
        self._image_publishers: Dict[str, ImagePublisher] = {}

        self._stop_capture = threading.Event()
        self._capture_threads: List[threading.Thread] = []

        # Hang-detection state, written by capture threads (one entry per
        # rig, keyed by name) and read/cleared by the hang-watchdog timer.
        # `_capture_started_lock` guards `_capture_started_at`; the marker
        # set `_hang_handled` is only ever touched from the timer
        # callback (single-threaded executor), so it needs no lock.
        self._capture_started_at: Dict[str, float] = {}
        self._capture_started_lock = threading.Lock()
        self._hang_handled: set = set()

        initialized = self._camera_manager.initialize()

        if not initialized:
            self.get_logger().error(
                "No stereo rigs could be initialized. "
                "Check the camera configuration and hardware."
            )
        else:
            self.get_logger().info(
                "Initialized rigs: "
                + str(self._camera_manager.get_enabled_cameras())
            )

        self._setup_publishers(config)
        self._start_capture_threads()

        self._diagnostics_timer = self.create_timer(
            self._DIAGNOSTICS_PERIOD_S, self._on_diagnostics_timer
        )
        self._hang_watchdog_timer = self.create_timer(
            hang_check_period_s, self._on_hang_watchdog_timer
        )

    # ------------------------------------------------------------------
    # Logging
    # ------------------------------------------------------------------

    def _install_logging_bridge(self) -> None:
        domain_logger = logging.getLogger(_DOMAIN_LOGGER_ROOT)
        domain_logger.setLevel(logging.DEBUG)
        self._logging_bridge = _RosLoggingBridge(self)
        domain_logger.addHandler(self._logging_bridge)
        # Domain loggers should only be seen via the ROS bridge above, not
        # duplicated to the default stderr root handler.
        domain_logger.propagate = False

    def _uninstall_logging_bridge(self) -> None:
        bridge = getattr(self, "_logging_bridge", None)
        if bridge is None:
            return
        logging.getLogger(_DOMAIN_LOGGER_ROOT).removeHandler(bridge)
        bridge.close()
        self._logging_bridge = None

    # ------------------------------------------------------------------
    # Configuration
    # ------------------------------------------------------------------

    def _load_config(self) -> dict:
        """
        Load rig configuration by parsing the YAML file directly.

        ROS2 Humble does not reliably flatten deeply nested YAML
        structures into individual parameters, so we read the file
        ourselves with PyYAML to get the full stereo_rigs tree.

        Any parse failure (malformed YAML syntax, an empty file, a file
        that doesn't have the expected mapping structure) is caught and
        logged clearly here rather than raised — this method runs
        during node construction, before rclpy has anything else set
        up, so an uncaught exception here would crash the whole process
        with a raw traceback instead of the same "no rigs configured"
        state a missing file already produces gracefully.
        """
        config_file = self.get_parameter("config_file").value

        if not config_file:
            config_file = self._default_config_path()

        if not config_file or not Path(config_file).exists():
            self.get_logger().error(
                f"Config file not found: '{config_file}'. "
                "Pass the config_file parameter or check your install."
            )
            return {"stereo_rigs": {}}

        self.get_logger().info(f"Loading config: {config_file}")

        try:
            with open(config_file, "r") as f:
                data = yaml.safe_load(f)
        except (yaml.YAMLError, OSError) as exc:
            self.get_logger().error(
                f"Failed to read/parse config file '{config_file}': {exc}. "
                "No rigs will be started until this is fixed."
            )
            return {"stereo_rigs": {}}

        if not isinstance(data, dict):
            self.get_logger().error(
                f"Config file '{config_file}' did not parse to a YAML "
                f"mapping (got {type(data).__name__}). Expected a "
                "'stereo_rigs:' (optionally wrapped in "
                "'camera_node: ros__parameters:'). No rigs will be started."
            )
            return {"stereo_rigs": {}}

        # Handle the ROS2 YAML wrapper: camera_node: ros__parameters: ...
        raw = data
        if isinstance(data.get("camera_node"), dict):
            raw = data["camera_node"].get("ros__parameters", {})
        elif isinstance(data.get("ros__parameters"), dict):
            raw = data["ros__parameters"]

        if not isinstance(raw, dict):
            raw = {}

        stereo_rigs = raw.get("stereo_rigs", {})
        if not isinstance(stereo_rigs, dict):
            self.get_logger().error(
                f"'stereo_rigs' in '{config_file}' is not a mapping "
                f"(got {type(stereo_rigs).__name__}) — ignoring it. "
                "No rigs will be started."
            )
            stereo_rigs = {}

        return {"stereo_rigs": stereo_rigs}

    def _default_config_path(self) -> str:
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory("mp01_camera")
            return os.path.join(share, "config", "camera.yaml")
        except Exception:
            return ""

    def _resolve_calibration_paths(self, config: dict) -> None:
        """
        Expand each rig's relative `calibration_file` to an absolute path.

        CameraManager (deliberately ROS-free — see its own module
        docstring) hands `calibration_file` straight to CalibrationLoader
        with no path resolution of its own, so a relative value would
        depend on this process's current working directory, which is
        unspecified for a `ros2 launch`/`ros2 run` process. Resolving it
        here, once, against this package's installed `config/` directory
        — the same `get_package_share_directory` mechanism
        `_default_config_path` already uses for `config_file` itself —
        lets `camera.yaml` reference a calibration file that ships with
        the package (e.g. `"front_stereo_calibration.yaml"`) without
        hardcoding an install-location-specific absolute path in the
        committed YAML. An already-absolute value is left untouched, so
        an operator can still point at a calibration file anywhere else
        on disk.
        """
        stereo_rigs = config.get("stereo_rigs", {})
        if not isinstance(stereo_rigs, dict):
            return

        share_config_dir = None
        for rig_config in stereo_rigs.values():
            if not isinstance(rig_config, dict):
                continue
            calibration_file = rig_config.get("calibration_file", "")
            if not calibration_file or os.path.isabs(calibration_file):
                continue
            if share_config_dir is None:
                try:
                    from ament_index_python.packages import get_package_share_directory
                    share_config_dir = os.path.join(
                        get_package_share_directory("mp01_camera"), "config",
                    )
                except Exception:
                    share_config_dir = ""
            if share_config_dir:
                rig_config["calibration_file"] = os.path.join(
                    share_config_dir, calibration_file
                )

    def _warn_if_udp_buffers_too_small(self, config: dict) -> None:
        """
        Warn loudly if the OS default UDP socket buffer can't hold one frame.

        A single 640x480 bgr8 frame is ~900KB; the stock Linux default
        UDP socket buffer (net.core.rmem_default / wmem_default) is
        ~208KB. Any subscriber whose socket only gets that default —
        including a plain `ros2 topic hz`, with no DDS transport
        profile of its own — silently loses data once it overflows.
        Confirmed live: `ros2 topic echo` reporting "A message was
        lost!!!" repeatedly, and `ros2 topic hz` showing a rate far
        below (and far less stable than) this node's own capture rate,
        while this node's own diagnostics stayed at 60fps/0 drops the
        whole time — because they never depend on delivery, only on
        local capture succeeding. See
        deploy/99-mp01-camera-udp-buffers.conf for the fix and the full
        diagnosis; config/fastdds_large_image_profile.xml is this
        node's own per-participant mitigation, but it only helps
        subscribers that load the same profile — it can't reach a
        plain, unconfigured one, which is exactly what this check is
        for: catching that gap at startup instead of leaving an
        operator to discover it via a mysteriously low `topic hz`.
        """
        try:
            with open("/proc/sys/net/core/rmem_default") as f:
                rmem_default = int(f.read().strip())
        except (OSError, ValueError):
            return  # not Linux, or /proc unavailable — nothing to check

        stereo_rigs = config.get("stereo_rigs", {})
        max_frame_bytes = 0
        for rig_config in stereo_rigs.values():
            if not rig_config.get("enabled", False):
                continue
            width = int(rig_config.get("width", 0))
            height = int(rig_config.get("height", 0))
            max_frame_bytes = max(max_frame_bytes, width * height * 3)

        if max_frame_bytes == 0 or rmem_default >= max_frame_bytes:
            return

        self.get_logger().warning(
            "OS default UDP socket buffer (net.core.rmem_default="
            f"{rmem_default} bytes) is smaller than one published frame "
            f"(~{max_frame_bytes} bytes for this configuration). Any "
            "subscriber that doesn't load a larger DDS transport "
            "profile of its own — including a plain `ros2 topic hz` — "
            "will silently lose data and never see the full published "
            "rate. Fix: `sudo sysctl -w net.core.rmem_default=4194304 "
            "net.core.wmem_default=4194304`, or install "
            "deploy/99-mp01-camera-udp-buffers.conf to make it "
            "permanent."
        )

    # ------------------------------------------------------------------
    # Publishers
    # ------------------------------------------------------------------

    def _setup_publishers(self, config: dict) -> None:
        stereo_rigs = config.get("stereo_rigs", {})

        for name, rig_config in stereo_rigs.items():
            if not rig_config.get("enabled", False):
                continue

            publisher = ImagePublisher(
                node=self,
                camera_name=name,
                topic_namespace=rig_config.get(
                    "topic_namespace", f"/camera/{name}"
                ),
                frame_id_left=rig_config.get(
                    "frame_id_left", f"{name}_left_optical"
                ),
                frame_id_right=rig_config.get(
                    "frame_id_right", f"{name}_right_optical"
                ),
                qos_reliability=rig_config.get("qos_reliability", "best_effort"),
            )

            self._image_publishers[name] = publisher
            self._diagnostics.register_camera(name)

    # ------------------------------------------------------------------
    # Capture threads
    # ------------------------------------------------------------------

    def _start_capture_threads(self) -> None:
        """Spawn one daemon capture thread per active rig."""
        for camera_name in self._camera_manager.get_enabled_cameras():
            t = threading.Thread(
                target=self._capture_loop,
                args=(camera_name,),
                name=f"capture/{camera_name}",
                daemon=True,
            )
            t.start()
            self._capture_threads.append(t)
            self.get_logger().info(f"Capture thread started for '{camera_name}'")

    def _capture_loop(self, camera_name: str) -> None:
        """
        Blocking capture loop for one stereo rig.

        Runs in a background thread so cv2.VideoCapture.read() never
        stalls the rclpy spin loop. Publishes every frame immediately
        after capture — the camera hardware gates the rate naturally.

        Every call into `camera.capture()` is guarded: any exception
        (a malformed frame, an unexpected driver error) is caught,
        logged with a full traceback, and treated as a dropped frame so
        it feeds into the same reconnect/backoff path as an ordinary
        `None` return — an unexpected exception here must never
        silently kill this thread and leave the rig permanently dark.

        Also includes a responsive-failure watchdog: if no frame has
        been captured successfully for `_reconnect_after_s` seconds
        (device unplugged, USB re-enumeration, driver hang that
        returns promptly), the underlying camera is torn down and
        rebuilt via CameraManager.reinitialize(), with capped
        exponential backoff between attempts so a permanently missing
        device doesn't spin the thread at full tilt. A truly blocked
        (non-responsive) capture() call is instead handled by the
        node's hang-watchdog timer, since this thread can't run its
        own recovery logic while stuck inside the call.
        """
        camera = self._camera_manager.get_camera(camera_name)
        publisher = self._image_publishers.get(camera_name)

        if camera is None or publisher is None:
            self.get_logger().error(
                f"No camera or publisher for '{camera_name}' — thread exiting."
            )
            return

        last_success = time.monotonic()
        next_reconnect_attempt = None
        backoff = self._RECONNECT_BACKOFF_INITIAL_S

        while not self._stop_capture.is_set():
            with self._capture_started_lock:
                self._capture_started_at[camera_name] = time.monotonic()

            try:
                frame = camera.capture()
            except Exception:
                self.get_logger().error(
                    f"[{camera_name}] unexpected exception in capture() — "
                    "treating as a dropped frame.",
                    exc_info=True,
                )
                frame = None
            finally:
                with self._capture_started_lock:
                    self._capture_started_at.pop(camera_name, None)

            if frame is None:
                self._diagnostics.record_drop(camera_name)

                stalled_for = time.monotonic() - last_success
                if stalled_for >= self._reconnect_after_s:
                    now = time.monotonic()
                    if next_reconnect_attempt is None or now >= next_reconnect_attempt:
                        self.get_logger().warning(
                            f"[{camera_name}] no frames for {stalled_for:.1f}s — "
                            "attempting to reopen the device."
                        )
                        if self._camera_manager.reinitialize(camera_name):
                            camera = self._camera_manager.get_camera(camera_name)
                            last_success = time.monotonic()
                            next_reconnect_attempt = None
                            backoff = self._RECONNECT_BACKOFF_INITIAL_S
                            status = camera.get_status() if camera is not None else None
                            if status is not None and not status.identity_confirmed:
                                # Reopening "successfully" against the wrong
                                # physical camera (device_name_match found no
                                # match, fell back to a plain device_index)
                                # must never read as an all-clear — see
                                # usb_camera.py's _resolve_device_index_by_name
                                # and ros_diagnostics.py's identity_confirmed
                                # handling for the rest of this signal's path.
                                self.get_logger().warning(
                                    f"[{camera_name}] reconnected, but could not "
                                    "confirm this is the originally configured "
                                    "camera — device_name_match found no "
                                    "matching hardware and a fallback "
                                    "device_index was used instead, which may "
                                    "be a DIFFERENT physical camera than "
                                    "before. Verify hardware identity before "
                                    "trusting this rig's output; see "
                                    "/diagnostics 'identity_confirmed' for "
                                    "this rig."
                                )
                            else:
                                self.get_logger().info(
                                    f"[{camera_name}] reconnected successfully."
                                )
                        else:
                            next_reconnect_attempt = now + backoff
                            self.get_logger().error(
                                f"[{camera_name}] reconnect failed — "
                                f"retrying in {backoff:.1f}s."
                            )
                            backoff = min(
                                backoff * 2.0, self._RECONNECT_BACKOFF_MAX_S
                            )
                    continue

                # Brief yield to avoid spinning at 100 % CPU on persistent
                # hardware failure before the stop event is checked again.
                self._stop_capture.wait(timeout=0.005)
                continue

            last_success = time.monotonic()
            next_reconnect_attempt = None
            backoff = self._RECONNECT_BACKOFF_INITIAL_S

            calibration = camera.get_calibration()

            try:
                publisher.publish(frame, calibration)
                self._diagnostics.record_frame(camera_name)
            except Exception as exc:
                self.get_logger().warning(
                    f"[{camera_name}] publish failed: {exc}"
                )

    # ------------------------------------------------------------------
    # Hang watchdog
    # ------------------------------------------------------------------

    def _on_hang_watchdog_timer(self) -> None:
        now = time.monotonic()
        with self._capture_started_lock:
            in_flight = dict(self._capture_started_at)

        newly_hung = find_newly_hung_rigs(
            in_flight, now, self._hang_timeout_s, self._hang_handled
        )
        if not newly_hung:
            return

        name = newly_hung[0]
        stuck_for = now - in_flight[name]
        self._hang_handled.add(name)

        self.get_logger().fatal(
            f"[{name}] capture() has been blocked for {stuck_for:.1f}s "
            "(suspected driver hang). This cannot be safely recovered "
            "in-process — terminating so a supervisor can restart with "
            "a clean process and device handle."
        )

        try:
            self._publish_final_hang_diagnostic(name, stuck_for)
        except Exception:
            self.get_logger().error(
                "Failed to publish final hang diagnostic before "
                "terminating.", exc_info=True,
            )

        self._terminate(1)

    def _publish_final_hang_diagnostic(self, name: str, stuck_for: float) -> None:
        statuses = self._camera_manager.get_status()
        array = build_diagnostic_array(statuses)
        for status in array.status:
            if status.hardware_id == name:
                from diagnostic_msgs.msg import DiagnosticStatus
                status.level = DiagnosticStatus.ERROR
                status.message = f"driver hang: blocked {stuck_for:.1f}s — restarting"
        array.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics_pub.publish(array)

    # ------------------------------------------------------------------
    # Diagnostics callback
    # ------------------------------------------------------------------

    def _on_diagnostics_timer(self) -> None:
        for name, metrics in self._diagnostics.summary().items():
            self.get_logger().info(
                f"[{name}] fps={metrics['fps']:.1f}  "
                f"drops={metrics['total_drops']}"
            )

        try:
            array = build_diagnostic_array(self._camera_manager.get_status())
            array.header.stamp = self.get_clock().now().to_msg()
            self._diagnostics_pub.publish(array)
        except Exception:
            self.get_logger().error(
                "Failed to publish /diagnostics.", exc_info=True,
            )

    # ------------------------------------------------------------------
    # Cleanup
    # ------------------------------------------------------------------

    def destroy_node(self) -> None:
        self._stop_capture.set()
        for t in self._capture_threads:
            t.join(timeout=2.0)
        self._camera_manager.shutdown()
        self._uninstall_logging_bridge()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # A second Ctrl-C landing here — e.g. while destroy_node() is
        # blocked inside a capture thread's t.join(timeout=2.0) — used
        # to raise a second, uncaught KeyboardInterrupt straight through
        # destroy_node() and out of this finally block, aborting the
        # process (observed as a SIGABRT) before camera.release() or
        # rclpy.shutdown() ever ran. That's exactly what leaves
        # /dev/video0 held open by a process that no longer responds to
        # signals. From here on, cleanup must run to completion
        # regardless of how many more times SIGINT arrives.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
