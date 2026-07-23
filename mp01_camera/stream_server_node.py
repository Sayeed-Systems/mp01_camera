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
- Default to loopback-only binding and require operators to explicitly
  opt in to any wider network exposure, optionally behind a shared
  token — this is a live video feed from a flying vehicle, not a
  convenience that should default to reachable from any network the
  flight computer happens to be on.
- Bound every client connection with a socket timeout and cap the
  number of concurrent viewers, so a stalled reader (or, if ever bound
  beyond loopback, a deliberately slow client) can only ever tie up a
  bounded number of threads instead of accumulating one dead thread
  per stall.

Does NOT
---------
- Perform any perception (rectification, disparity, depth).
- Persist or record video.
- Own camera hardware.
"""

import hmac
import select
import signal
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional
from urllib.parse import parse_qs, quote, urlparse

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
_BOUNDARY = "mp01frame"
_STALE_AFTER_S = 2.0
_STALENESS_CHECK_PERIOD_S = 1.0
_LOOPBACK_HOSTS = ("127.0.0.1", "localhost", "::1")

# Bounds a single client connection's socket operations (both the
# initial request read and every subsequent frame write). Without
# this, a reader that stops draining its TCP receive buffer leaves
# `self.wfile.write()` blocked forever — ThreadingHTTPServer gives
# every connection its own thread with no timeout of its own, so a
# stalled client would otherwise tie up that thread permanently.
_CLIENT_SOCKET_TIMEOUT_S = 5.0

# Concurrent /stream.mjpg viewers, independent of _CLIENT_SOCKET_TIMEOUT_S:
# even well-behaved clients each hold a thread for as long as they watch,
# so this caps worst-case thread count regardless of how well-behaved any
# individual client is. Overridable via the `max_clients` parameter.
_DEFAULT_MAX_CLIENTS = 4


def _render_index_page(auth_token: str) -> str:
    stream_src = "/stream.mjpg"
    if auth_token:
        stream_src += f"?token={quote(auth_token, safe='')}"
    return f"""<!doctype html>
<html><head><title>mp01_camera live stream</title>
<style>
  body {{ margin:0; background:#0d1210; display:flex; align-items:center;
         justify-content:center; height:100vh; }}
  img {{ max-width:100%; max-height:100%; }}
</style></head>
<body><img src="{stream_src}" alt="mp01_camera stereo stream"></body></html>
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
    auth_token: str = ""
    connection_slots: threading.Semaphore = None  # type: ignore[assignment]

    def setup(self) -> None:
        # See _CLIENT_SOCKET_TIMEOUT_S above — runs once per accepted
        # TCP connection, before the request/response streams that
        # connection's socket is wrapped into rfile/wfile, so this
        # bounds the whole connection's lifetime of reads and writes.
        self.request.settimeout(_CLIENT_SOCKET_TIMEOUT_S)
        super().setup()

    def log_message(self, fmt, *args):
        pass  # keep stdout clean; ROS logging covers this node already

    def _authorized(self) -> bool:
        """Constant-time check: disabled (empty token) always passes."""
        if not self.auth_token:
            return True
        query = parse_qs(urlparse(self.path).query)
        provided = query.get("token", [""])[0]
        return hmac.compare_digest(provided, self.auth_token)

    def do_GET(self):
        if not self._authorized():
            self.send_response(403)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.end_headers()
            self.wfile.write(b"Forbidden: missing or incorrect ?token=\n")
            return

        if self.path.split("?", 1)[0] in ("/", "/index.html"):
            body = _render_index_page(self.auth_token).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path.split("?", 1)[0] == "/stream.mjpg":
            self._stream_mjpeg()
            return

        self.send_response(404)
        self.end_headers()

    def _stream_mjpeg(self) -> None:
        # Every viewer holds this thread for as long as they watch, so
        # this is the backstop against unbounded thread growth even
        # from well-behaved clients — independent of the per-connection
        # socket timeout above, which only catches a stalled one.
        if not self.connection_slots.acquire(blocking=False):
            self.send_response(503)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Retry-After", "5")
            self.end_headers()
            self.wfile.write(b"Too many concurrent viewers - try again shortly.\n")
            return

        try:
            self.send_response(200)
            self.send_header(
                "Content-Type", f"multipart/x-mixed-replace; boundary={_BOUNDARY}"
            )
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.end_headers()

            min_period = 1.0 / self.target_fps if self.target_fps > 0 else 0.0
            last_sent_version = -1
            last_sent_at = 0.0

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
                    # No fresh frame to send yet. A failed write is
                    # normally what surfaces a client disconnect (see
                    # the except clause below) — but if frames are
                    # sparse, or the camera has never published one at
                    # all, this branch could run for a long time (or
                    # forever) without ever attempting a write, during
                    # which a client that's actually long gone would
                    # sit here holding a connection slot permanently.
                    # This client is never expected to send anything
                    # after its initial GET, so any readability here
                    # means the peer closed the connection — recv()
                    # returns b"" on a graceful close — which this
                    # checks without blocking, instead of waiting on a
                    # write that may never come.
                    readable, _, _ = select.select([self.connection], [], [], 0.005)
                    if readable and not self.connection.recv(1, socket.MSG_PEEK):
                        break
        except (BrokenPipeError, ConnectionResetError, socket.timeout):
            pass  # client closed the tab, or stopped reading — not an error
        finally:
            self.connection_slots.release()


def _bind_http_server(
    host: str, port: int, handler, max_attempts: int = 5
) -> ThreadingHTTPServer:
    """
    Bind the HTTP server, retrying on consecutive ports if needed.

    Trying the next port instead of crashing the node outright handles
    the common case of a previous stream_server_node instance still
    holding the requested port.

    Raises
    ------
    OSError
        If no port in [port, port + max_attempts) could be bound.

    """
    last_error: Optional[OSError] = None
    for offset in range(max_attempts):
        candidate = port + offset
        try:
            return ThreadingHTTPServer((host, candidate), handler)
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
        self.declare_parameter("bind_host", "127.0.0.1")
        self.declare_parameter("auth_token", "")
        self.declare_parameter("target_fps", 30.0)
        self.declare_parameter("jpeg_quality", 80)
        self.declare_parameter("sync_slop_s", 0.05)
        self.declare_parameter("max_width", 0)
        self.declare_parameter("max_clients", _DEFAULT_MAX_CLIENTS)

        self._namespace = self.get_parameter("topic_namespace").value.rstrip("/")
        requested_port = int(self.get_parameter("port").value)
        bind_host = self.get_parameter("bind_host").value
        auth_token = self.get_parameter("auth_token").value
        target_fps = float(self.get_parameter("target_fps").value)
        self._jpeg_quality = int(self.get_parameter("jpeg_quality").value)
        sync_slop_s = float(self.get_parameter("sync_slop_s").value)
        self._max_width = int(self.get_parameter("max_width").value)
        max_clients = int(self.get_parameter("max_clients").value)

        # Encoding (resize/hstack/JPEG) is real CPU cost. Doing it for
        # every received frame at the camera's native rate when only
        # target_fps is ever served wastes CPU proportional to
        # (source_fps / target_fps) — invisible on a beefy dev machine,
        # but on constrained embedded hardware that waste is exactly
        # what causes this callback to fall behind the incoming
        # best-effort image stream, which then silently drops the
        # oldest queued messages once the (small, best-effort) DDS
        # queue fills — and *that* is what shows up as stutter in the
        # served stream, not anything wrong with capture itself.
        self._min_encode_period_s = 1.0 / target_fps if target_fps > 0 else 0.0
        self._last_encoded_mono = 0.0

        if bind_host not in _LOOPBACK_HOSTS:
            if auth_token:
                self.get_logger().warning(
                    f"stream_server_node is binding to '{bind_host}' "
                    "(not loopback-only) — this exposes a live video feed "
                    "beyond localhost. A token is configured, but this is "
                    "still plain, unencrypted HTTP: treat it as a "
                    "convenience, not real access control."
                )
            else:
                self.get_logger().warning(
                    f"stream_server_node is binding to '{bind_host}' "
                    "(not loopback-only) with NO auth_token configured — "
                    "this exposes a live, unauthenticated video feed to "
                    "that entire network. Set auth_token, or bind to "
                    "127.0.0.1 and use an SSH tunnel / port-forward "
                    "instead, unless this exposure is genuinely intended."
                )

        self._bridge = CvBridge()
        self._latest = _LatestFrame()
        self._frame_count = 0
        self._fps = 0.0
        self._t_fps = time.monotonic()
        self._last_received_mono = 0.0
        self._last_combined_frame: Optional[np.ndarray] = None
        self._stale_flagged = False

        left_sub = message_filters.Subscriber(
            self, Image, f"{self._namespace}/left/image_raw", qos_profile=_IMAGE_QOS,
        )
        right_sub = message_filters.Subscriber(
            self, Image, f"{self._namespace}/right/image_raw", qos_profile=_IMAGE_QOS,
        )
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [left_sub, right_sub], queue_size=10, slop=sync_slop_s,
        )
        self._sync.registerCallback(self._on_stereo_pair)

        handler = type("_BoundHandler", (_MjpegHandler,), {
            "latest": self._latest,
            "target_fps": target_fps,
            "auth_token": auth_token,
            "connection_slots": threading.Semaphore(max_clients),
        })
        try:
            self._httpd = _bind_http_server(bind_host, requested_port, handler)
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
            f"Streaming '{self._namespace}' at http://{bind_host}:{bound_port}/ "
            f"(target {target_fps:.0f} fps, jpeg q={self._jpeg_quality}, "
            f"max {max_clients} concurrent client(s))"
        )

    def _on_stereo_pair(self, left_msg: Image, right_msg: Image) -> None:
        now = time.monotonic()

        # Staleness tracking is decoupled from encode throttling below —
        # it must reflect "are fresh messages still arriving at all",
        # not "did we bother to encode this particular one".
        self._last_received_mono = now
        if self._stale_flagged:
            self.get_logger().info(
                f"[{self._namespace}] frames resumed after a stale period."
            )
            self._stale_flagged = False

        if now - self._last_encoded_mono < self._min_encode_period_s:
            return
        self._last_encoded_mono = now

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

        if self._max_width > 0 and combined.shape[1] > self._max_width:
            scale = self._max_width / combined.shape[1]
            combined = cv2.resize(
                combined, (self._max_width, int(combined.shape[0] * scale))
            )

        self._last_combined_frame = combined
        self._publish_frame(combined)

        self._frame_count += 1
        elapsed = now - self._t_fps
        if elapsed >= 1.0:
            self._fps = self._frame_count / elapsed
            self._frame_count = 0
            self._t_fps = now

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
        self._http_thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StreamServerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # See camera_node.py's main() for why: a second Ctrl-C landing
        # while destroy_node() is blocked inside self._http_thread.join()
        # would otherwise raise a second, uncaught KeyboardInterrupt and
        # abort the process before the HTTP server socket is closed.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
