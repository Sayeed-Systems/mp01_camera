"""
ROS2 stereo viewer node for MP-01.

Subscribes to one rig's left/right image topics (as published by
CameraNode), time-synchronizes the pair, and displays them side by side
in an OpenCV window with an FPS/status overlay.

Responsibilities
----------------
- Subscribe to {topic_namespace}/left/image_raw and .../right/image_raw.
- Approximately time-synchronize left/right frames.
- Render a combined side-by-side view with FPS and staleness overlay.
- Degrade gracefully (log-only mode) when no X display is available,
  instead of crashing the node.

Does NOT
---------
- Perform any perception (rectification, disparity, depth).
- Publish any topics.
- Own camera hardware.
"""

import os
import signal
import time
from typing import Optional

import cv2
import numpy as np
import message_filters
import rclpy
import rclpy.executors
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

# Must match ImagePublisher's default QoS (best_effort) — a subscriber
# requesting Reliable against a Best-Effort publisher is an
# incompatible-QoS mismatch that silently delivers zero messages (no
# error, just a one-line warning easy to miss in a log).
_IMAGE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)
_STALE_AFTER_S = 2.0


class CameraViewerNode(Node):

    def __init__(self):
        super().__init__("camera_viewer_node")

        self.declare_parameter("topic_namespace", "/camera/front")
        self.declare_parameter("window_name", "MP01 Stereo Viewer")
        self.declare_parameter("display_rate_hz", 30.0)
        self.declare_parameter("sync_slop_s", 0.05)

        self._namespace = self.get_parameter("topic_namespace").value.rstrip("/")
        self._window_name = self.get_parameter("window_name").value
        display_rate_hz = float(self.get_parameter("display_rate_hz").value)
        sync_slop_s = float(self.get_parameter("sync_slop_s").value)

        self._bridge = CvBridge()
        self._latest_pair: Optional[tuple] = None
        self._last_received_mono = 0.0
        self._frame_count = 0
        self._fps = 0.0
        self._t_fps = time.monotonic()

        self._has_display = bool(os.environ.get("DISPLAY"))
        if not self._has_display:
            self.get_logger().warning(
                "No DISPLAY set — running in headless mode. Frame stats will "
                "be logged but no window will be shown. Set DISPLAY (e.g. via "
                "X11 forwarding or a local X server) to see the live view."
            )
        else:
            try:
                cv2.namedWindow(self._window_name, cv2.WINDOW_NORMAL)
            except cv2.error as exc:
                self.get_logger().error(
                    f"Failed to create display window despite DISPLAY being "
                    f"set — falling back to headless mode: {exc}"
                )
                self._has_display = False

        left_sub = message_filters.Subscriber(
            self, Image, f"{self._namespace}/left/image_raw",
            qos_profile=_IMAGE_QOS,
        )
        right_sub = message_filters.Subscriber(
            self, Image, f"{self._namespace}/right/image_raw",
            qos_profile=_IMAGE_QOS,
        )
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [left_sub, right_sub], queue_size=10, slop=sync_slop_s,
        )
        self._sync.registerCallback(self._on_stereo_pair)

        self._display_timer = self.create_timer(
            1.0 / display_rate_hz, self._on_display_timer
        )

        self.get_logger().info(
            f"Viewing '{self._namespace}' — "
            f"display={'window' if self._has_display else 'headless/log-only'}"
        )

    # ------------------------------------------------------------------
    # Subscription callback
    # ------------------------------------------------------------------

    def _on_stereo_pair(self, left_msg: Image, right_msg: Image) -> None:
        try:
            left = self._bridge.imgmsg_to_cv2(left_msg, desired_encoding="bgr8")
            right = self._bridge.imgmsg_to_cv2(right_msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().warning(f"cv_bridge conversion failed: {exc}")
            return

        self._latest_pair = (left, right)
        self._last_received_mono = time.monotonic()

        self._frame_count += 1
        elapsed = time.monotonic() - self._t_fps
        if elapsed >= 1.0:
            self._fps = self._frame_count / elapsed
            self._frame_count = 0
            self._t_fps = time.monotonic()

    # ------------------------------------------------------------------
    # Display timer
    # ------------------------------------------------------------------

    def _on_display_timer(self) -> None:
        if self._latest_pair is None:
            return

        left, right = self._latest_pair
        stale = (time.monotonic() - self._last_received_mono) > _STALE_AFTER_S

        combined = self._compose_side_by_side(left, right)
        self._draw_overlay(combined, stale)

        if not self._has_display:
            return

        try:
            cv2.imshow(self._window_name, combined)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                self.get_logger().info("Quit key received — shutting down.")
                rclpy.shutdown()
        except cv2.error as exc:
            self.get_logger().error(
                f"cv2.imshow failed — disabling further display attempts: {exc}"
            )
            self._has_display = False

    # ------------------------------------------------------------------
    # Rendering helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _compose_side_by_side(left: np.ndarray, right: np.ndarray) -> np.ndarray:
        if left.shape[0] != right.shape[0]:
            target_h = min(left.shape[0], right.shape[0])
            left = cv2.resize(left, (int(left.shape[1] * target_h / left.shape[0]), target_h))
            right = cv2.resize(right, (int(right.shape[1] * target_h / right.shape[0]), target_h))
        return np.hstack([left, right])

    def _draw_overlay(self, frame: np.ndarray, stale: bool) -> None:
        color = (0, 60, 220) if stale else (0, 220, 0)
        status = "STALE" if stale else "LIVE"
        cv2.putText(
            frame, f"{self._namespace}  [{status}]  {self._fps:.1f} fps",
            (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA,
        )
        mid = frame.shape[1] // 2
        cv2.line(frame, (mid, 0), (mid, frame.shape[0]), (80, 80, 80), 1)

    # ------------------------------------------------------------------
    # Cleanup
    # ------------------------------------------------------------------

    def destroy_node(self) -> None:
        if self._has_display:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraViewerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # See camera_node.py's main() for why: cleanup below must not be
        # abortable by a second Ctrl-C, even though this node's own
        # destroy_node() has no blocking call today — keeping all three
        # of this package's node entry points consistent here.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
