"""
ROS2 MJPEG stream server node for MP-01.

Subscribes to one rig's left/right image topics, composes a side-by-side
view, and serves it as a non-stop MJPEG stream over plain HTTP
(multipart/x-mixed-replace) so it can be opened directly in any browser
with no ROS tooling on the viewing side.

Responsibilities
----------------
- Subscribe to {topic_namespace}/left/image_raw and .../right/image_raw.
- Approximately time-synchronize left/right frames.
- Always serve the most recently received frame — never queues, so the
  stream cannot build up latency under load.
- Run an HTTP server on a background thread (does not block rclpy spin).
- Overlay a visible "STALE" warning if no new frame has arrived for a
  while, instead of silently serving a frozen last frame forever.

Does NOT
---------
- Perform any perception (rectification, disparity, depth).
- Persist or record video.
- Own camera hardware.
"""

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional

import cv2
import numpy as np
import message_filters
import rclpy
import rclpy.executors
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from sensor_msgs.msg import Image

_QOS_DEPTH = 10
_BOUNDARY = "mp01frame"
_STALE_AFTER_S = 2.0
_STALENESS_CHECK_PERIOD_S = 1.0

_INDEX_PAGE = """<!doctype html>
<html><head><title>mp01_camera live stream</title>
<style>
  body { margin:0; background:#0d1210; display:flex; align-items:center;
         justify-content:center; height:100vh; }
  img { max-width:100%; max-height:100%; }
</style></head>
<body><img src="/stream.mjpg" alt="mp01_camera stereo stream"></body></html>
"""


class _LatestFrame:
    """Thread-safe single-slot mailbox — always holds the newest JPEG only."""

    def __init__(self):
        self._lock = threading.Lock()
        self._jpeg: Optional[bytes] = None
        self._version = 0

    def set(self, jpeg: bytes) -> None:
        with self._lock:
            self._jpeg = jpeg
            self._version += 1

    def get(self):
        with self._lock:
            return self._jpeg, self._version


class _MjpegHandler(BaseHTTPRequestHandler):
    latest: _LatestFrame = None  # type: ignore[assignment]
    target_fps: float = 30.0

    def log_message(self, fmt, *args):
        pass  # keep stdout clean; ROS logging covers this node already

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = _INDEX_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path == "/stream.mjpg":
            self._stream_mjpeg()
            return

        self.send_response(404)
        self.end_headers()

    def _stream_mjpeg(self) -> None:
        self.send_response(200)
        self.send_header(
            "Content-Type", f"multipart/x-mixed-replace; boundary={_BOUNDARY}"
        )
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.end_headers()

        min_period = 1.0 / self.target_fps
        last_sent_version = -1
        last_sent_at = 0.0

        try:
            while True:
                jpeg, version = self.latest.get()
                now = time.monotonic()
                if (
                    jpeg is not None
                    and version != last_sent_version
                    and (now - last_sent_at) >= min_period
                ):
                    self.wfile.write(f"--{_BOUNDARY}\r\n".encode("ascii"))
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii"))
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                    last_sent_version = version
                    last_sent_at = now
                else:
                    time.sleep(0.005)
        except (BrokenPipeError, ConnectionResetError):
            pass  # client closed the tab — not an error


def _bind_http_server(port: int, handler, max_attempts: int = 5) -> ThreadingHTTPServer:
    """
    Bind the HTTP server, trying consecutive ports if the requested one
    is already taken (e.g. a previous stream_server_node instance still
    running) instead of crashing the node outright.

    Raises
    ------
    OSError
        If no port in [port, port + max_attempts) could be bound.
    """
    last_error: Optional[OSError] = None
    for offset in range(max_attempts):
        candidate = port + offset
        try:
            return ThreadingHTTPServer(("0.0.0.0", candidate), handler)
        except OSError as exc:
            last_error = exc
            if offset < max_attempts - 1:
                continue
    assert last_error is not None
    raise last_error


class StreamServerNode(Node):

    def __init__(self):
        super().__init__("stream_server_node")

        self.declare_parameter("topic_namespace", "/camera/front")
        self.declare_parameter("port", 8080)
        self.declare_parameter("target_fps", 30.0)
        self.declare_parameter("jpeg_quality", 80)
        self.declare_parameter("sync_slop_s", 0.05)

        self._namespace = self.get_parameter("topic_namespace").value.rstrip("/")
        requested_port = int(self.get_parameter("port").value)
        target_fps = float(self.get_parameter("target_fps").value)
        self._jpeg_quality = int(self.get_parameter("jpeg_quality").value)
        sync_slop_s = float(self.get_parameter("sync_slop_s").value)

        self._bridge = CvBridge()
        self._latest = _LatestFrame()
        self._frame_count = 0
        self._fps = 0.0
        self._t_fps = time.monotonic()
        self._last_received_mono = 0.0
        self._last_combined_frame: Optional[np.ndarray] = None
        self._stale_flagged = False

        left_sub = message_filters.Subscriber(
            self, Image, f"{self._namespace}/left/image_raw", qos_profile=_QOS_DEPTH,
        )
        right_sub = message_filters.Subscriber(
            self, Image, f"{self._namespace}/right/image_raw", qos_profile=_QOS_DEPTH,
        )
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [left_sub, right_sub], queue_size=10, slop=sync_slop_s,
        )
        self._sync.registerCallback(self._on_stereo_pair)

        handler = type("_BoundHandler", (_MjpegHandler,), {
            "latest": self._latest,
            "target_fps": target_fps,
        })
        try:
            self._httpd = _bind_http_server(requested_port, handler)
        except OSError as exc:
            self.get_logger().fatal(
                f"Could not bind an HTTP port starting at {requested_port} "
                f"(tried {requested_port}-{requested_port + 4}): {exc}. "
                "This usually means another stream_server_node is already "
                "running — check `ps aux | grep stream_server_node` and "
                "stop it, or launch this one with a different 'port' "
                "parameter."
            )
            raise

        bound_port = self._httpd.server_address[1]
        if bound_port != requested_port:
            self.get_logger().warning(
                f"Port {requested_port} was unavailable — bound to "
                f"{bound_port} instead."
            )

        self._http_thread = threading.Thread(
            target=self._httpd.serve_forever, name="mjpeg-http", daemon=True,
        )
        self._http_thread.start()

        self._stats_timer = self.create_timer(10.0, self._on_stats_timer)
        self._staleness_timer = self.create_timer(
            _STALENESS_CHECK_PERIOD_S, self._on_staleness_timer
        )

        self.get_logger().info(
            f"Streaming '{self._namespace}' at http://0.0.0.0:{bound_port}/ "
            f"(target {target_fps:.0f} fps, jpeg q={self._jpeg_quality})"
        )

    def _on_stereo_pair(self, left_msg: Image, right_msg: Image) -> None:
        try:
            left = self._bridge.imgmsg_to_cv2(left_msg, desired_encoding="bgr8")
            right = self._bridge.imgmsg_to_cv2(right_msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().warning(f"cv_bridge conversion failed: {exc}")
            return

        if left.shape[0] != right.shape[0]:
            h = min(left.shape[0], right.shape[0])
            left = cv2.resize(left, (int(left.shape[1] * h / left.shape[0]), h))
            right = cv2.resize(right, (int(right.shape[1] * h / right.shape[0]), h))
        combined = np.hstack([left, right])

        self._last_combined_frame = combined
        self._last_received_mono = time.monotonic()
        if self._stale_flagged:
            self.get_logger().info(
                f"[{self._namespace}] frames resumed after a stale period."
            )
            self._stale_flagged = False

        self._publish_frame(combined)

        self._frame_count += 1
        elapsed = time.monotonic() - self._t_fps
        if elapsed >= 1.0:
            self._fps = self._frame_count / elapsed
            self._frame_count = 0
            self._t_fps = time.monotonic()

    def _publish_frame(self, frame: np.ndarray) -> None:
        ok, buf = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
        )
        if ok:
            self._latest.set(buf.tobytes())

    def _on_staleness_timer(self) -> None:
        if self._last_combined_frame is None:
            return  # never received a frame yet — nothing to mark stale

        stale_for = time.monotonic() - self._last_received_mono
        if stale_for < _STALE_AFTER_S:
            return

        if not self._stale_flagged:
            self.get_logger().warning(
                f"[{self._namespace}] no new frames for {stale_for:.1f}s — "
                "marking the stream STALE (is camera_node still running?)."
            )
            self._stale_flagged = True

        # Re-draw the staleness banner on every check so the displayed
        # "Nx.s" duration keeps counting up for anyone watching, rather
        # than freezing on the value from the moment it first went stale.
        annotated = self._last_combined_frame.copy()
        cv2.putText(
            annotated, f"STALE - no frames for {stale_for:.0f}s",
            (10, annotated.shape[0] - 16), cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 60, 220), 2, cv2.LINE_AA,
        )
        self._publish_frame(annotated)

    def _on_stats_timer(self) -> None:
        self.get_logger().info(f"[{self._namespace}] encode fps={self._fps:.1f}")

    def destroy_node(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StreamServerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
