"""
Tests for stream_server_node's network-exposure defaults and auth gate.

This is a live video feed off a flying vehicle — it must default to
loopback-only and require an explicit, informed opt-in (and ideally a
token) before it's reachable from any wider network. These tests pin
down that default and the auth gate's logic; they don't stand up a
full HTTP client/server round trip (the existing MJPEG streaming logic
itself is unchanged and was already verified manually against real
hardware in the earlier session).
"""

import socket
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import rclpy
from sensor_msgs.msg import Image

from mp01_camera.stream_server_node import (
    StreamServerNode,
    _CLIENT_SOCKET_TIMEOUT_S,
    _MjpegHandler,
    _render_index_page,
)


def _authorized(path: str, token: str) -> bool:
    fake_handler = SimpleNamespace(path=path, auth_token=token)
    return _MjpegHandler._authorized(fake_handler)


class TestAuthGate:
    def test_disabled_token_allows_everything(self):
        assert _authorized("/stream.mjpg", token="") is True

    def test_missing_token_query_param_is_forbidden(self):
        assert _authorized("/stream.mjpg", token="secret") is False

    def test_correct_token_is_authorized(self):
        assert _authorized("/stream.mjpg?token=secret", token="secret") is True

    def test_incorrect_token_is_forbidden(self):
        assert _authorized("/stream.mjpg?token=wrong", token="secret") is False


class TestIndexPageEmbedsToken:
    def test_no_token_produces_plain_stream_src(self):
        page = _render_index_page("")
        assert 'src="/stream.mjpg"' in page

    def test_token_is_embedded_in_stream_src(self):
        page = _render_index_page("secret")
        assert 'src="/stream.mjpg?token=secret"' in page

    def test_token_is_url_encoded_before_embedding(self):
        page = _render_index_page('a&b" c')
        assert 'src="/stream.mjpg?token=a%26b%22%20c"' in page


class TestMjpegRateHandling:
    def test_zero_target_fps_does_not_divide_by_zero(self):
        fake_handler = SimpleNamespace(
            target_fps=0.0,
            latest=MagicMock(),
            wfile=MagicMock(),
            send_response=MagicMock(),
            send_header=MagicMock(),
            end_headers=MagicMock(),
            connection_slots=threading.Semaphore(1),
        )
        fake_handler.latest.get.side_effect = KeyboardInterrupt

        try:
            _MjpegHandler._stream_mjpeg(fake_handler)
        except KeyboardInterrupt:
            pass

        fake_handler.send_response.assert_called_once_with(200)


class TestConnectionCap:
    """
    /stream.mjpg must reject viewers past the configured concurrency cap.

    Every viewer holds a dedicated thread for as long as they watch, so
    unlike the per-connection socket timeout (which only catches a
    stalled client), this is the backstop against unbounded thread
    growth from any number of well-behaved simultaneous viewers.
    """

    def test_stream_rejected_with_503_when_slots_exhausted(self):
        fake_handler = SimpleNamespace(
            connection_slots=threading.Semaphore(0),  # already fully booked
            send_response=MagicMock(),
            send_header=MagicMock(),
            end_headers=MagicMock(),
            wfile=MagicMock(),
        )

        _MjpegHandler._stream_mjpeg(fake_handler)

        fake_handler.send_response.assert_called_once_with(503)

    def test_slot_is_released_after_client_disconnects(self):
        slots = threading.Semaphore(1)
        fake_handler = SimpleNamespace(
            connection_slots=slots,
            target_fps=30.0,
            latest=MagicMock(),
            wfile=MagicMock(),
            send_response=MagicMock(),
            send_header=MagicMock(),
            end_headers=MagicMock(),
        )
        fake_handler.latest.get.side_effect = BrokenPipeError

        _MjpegHandler._stream_mjpeg(fake_handler)

        # If the slot weren't released, this acquire would find none available.
        assert slots.acquire(blocking=False) is True


class TestIdleConnectionDetectsDisconnect:
    """
    A client that disconnects while no frame is available must not leak its slot.

    Regression coverage for a real gap found while smoke-testing the
    connection cap: when a fresh frame is never available (jpeg stays
    None — the camera hasn't published one yet, or ever), the polling
    loop never attempts a write, so it would never notice — via the
    normal BrokenPipeError path — that the client already disconnected,
    leaking that connection slot permanently.
    """

    def test_slot_is_released_when_idle_client_disconnects(self):
        server_sock, client_sock = socket.socketpair()
        try:
            slots = threading.Semaphore(1)
            fake_handler = SimpleNamespace(
                connection_slots=slots,
                connection=server_sock,
                target_fps=30.0,
                latest=MagicMock(),
                wfile=MagicMock(),
                send_response=MagicMock(),
                send_header=MagicMock(),
                end_headers=MagicMock(),
            )
            fake_handler.latest.get.return_value = (None, 0)  # no frame ever published

            client_sock.close()  # simulate the viewer disconnecting

            finished = threading.Event()

            def run():
                _MjpegHandler._stream_mjpeg(fake_handler)
                finished.set()

            t = threading.Thread(target=run, daemon=True)
            t.start()
            try:
                assert finished.wait(timeout=2.0), (
                    "_stream_mjpeg never noticed the idle client had "
                    "disconnected — it would hold its slot forever."
                )
            finally:
                t.join(timeout=1.0)

            # If the slot weren't released, this acquire would find none available.
            assert slots.acquire(blocking=False) is True
        finally:
            server_sock.close()


class TestClientSocketTimeout:
    """
    A stalled reader must not tie up its connection's thread forever.

    ThreadingHTTPServer gives every connection its own thread with no
    timeout of its own — setup() is the one place that bounds every
    socket read/write for the connection's lifetime.
    """

    def test_setup_applies_client_socket_timeout(self):
        handler = object.__new__(_MjpegHandler)
        handler.request = MagicMock()

        handler.setup()

        handler.request.settimeout.assert_called_once_with(_CLIENT_SOCKET_TIMEOUT_S)


def _make_node(args):
    rclpy.init(args=["--ros-args"] + args if args else None)
    try:
        return StreamServerNode()
    except Exception:
        rclpy.shutdown()
        raise


def _teardown_node(node):
    node.destroy_node()
    rclpy.shutdown()


class TestBindHostDefaults:
    def test_defaults_to_loopback(self):
        node = _make_node(["-p", "port:=18180"])
        try:
            assert node._httpd.server_address[0] == "127.0.0.1"
        finally:
            _teardown_node(node)

    def test_explicit_port_is_honored(self):
        node = _make_node(["-p", "port:=18181"])
        try:
            assert node._httpd.server_address[1] == 18181
        finally:
            _teardown_node(node)

    def test_explicit_bind_host_override_is_honored(self):
        node = _make_node(["-p", "bind_host:=127.0.0.1", "-p", "port:=18182"])
        try:
            assert node._httpd.server_address[0] == "127.0.0.1"
        finally:
            _teardown_node(node)


def _fake_image_pair():
    left = np.zeros((10, 10, 3), dtype=np.uint8)
    right = np.zeros((10, 10, 3), dtype=np.uint8)
    return Image(), Image(), left, right


class TestEncodeThrottling:
    """
    Verify encoding is throttled to target_fps, not the source rate.

    `_on_stereo_pair` must not do the expensive resize/hstack/JPEG-encode
    work for every frame at the camera's native rate when only
    `target_fps` is ever served over HTTP.

    Regression coverage for a real bug found while diagnosing reported
    browser stutter: the encode used to run unconditionally on every
    callback, wasting CPU proportional to (source_fps / target_fps) —
    invisible on a fast dev machine, but exactly the kind of waste that
    causes a subscriber callback to fall behind its incoming
    best-effort image stream on constrained embedded hardware, which
    then drops queued messages and shows up as stutter.
    """

    def test_second_frame_within_target_period_is_skipped(self):
        node = _make_node(["-p", "port:=18190", "-p", "target_fps:=10.0"])
        try:
            left_msg, right_msg, left, right = _fake_image_pair()
            node._bridge = MagicMock()
            node._bridge.imgmsg_to_cv2.side_effect = [left, right, left, right]

            node._on_stereo_pair(left_msg, right_msg)
            first_frame = node._last_combined_frame
            assert first_frame is not None

            # Called again immediately — well within the 1/10s target
            # period — must not re-run the (mocked) conversion.
            node._on_stereo_pair(left_msg, right_msg)
            assert node._bridge.imgmsg_to_cv2.call_count == 2  # not 4
        finally:
            _teardown_node(node)

    def test_staleness_tracking_still_updates_when_throttled(self):
        """Staleness must reflect message arrival, not encode throttling."""
        node = _make_node(["-p", "port:=18191", "-p", "target_fps:=10.0"])
        try:
            left_msg, right_msg, left, right = _fake_image_pair()
            node._bridge = MagicMock()
            node._bridge.imgmsg_to_cv2.return_value = left

            node._on_stereo_pair(left_msg, right_msg)
            first_received = node._last_received_mono

            node._on_stereo_pair(left_msg, right_msg)  # throttled
            assert node._last_received_mono > first_received
        finally:
            _teardown_node(node)

    def test_frame_after_target_period_elapses_is_processed(self):
        node = _make_node(["-p", "port:=18192", "-p", "target_fps:=1000.0"])
        try:
            left_msg, right_msg, left, right = _fake_image_pair()
            node._bridge = MagicMock()
            node._bridge.imgmsg_to_cv2.return_value = left

            node._on_stereo_pair(left_msg, right_msg)
            node._last_encoded_mono -= 1.0  # simulate the period elapsing
            node._on_stereo_pair(left_msg, right_msg)

            assert node._bridge.imgmsg_to_cv2.call_count == 4
        finally:
            _teardown_node(node)


class TestMaxWidthDownscale:
    def test_combined_frame_is_downscaled_to_max_width(self):
        node = _make_node(["-p", "port:=18193", "-p", "max_width:=5"])
        try:
            left_msg, right_msg, _left, _right = _fake_image_pair()
            wide_left = np.zeros((10, 10, 3), dtype=np.uint8)
            wide_right = np.zeros((10, 10, 3), dtype=np.uint8)
            node._bridge = MagicMock()
            node._bridge.imgmsg_to_cv2.side_effect = [wide_left, wide_right]

            node._on_stereo_pair(left_msg, right_msg)

            assert node._last_combined_frame.shape[1] == 5
        finally:
            _teardown_node(node)

    def test_max_width_zero_disables_downscale(self):
        node = _make_node(["-p", "port:=18194"])
        try:
            left_msg, right_msg, left, right = _fake_image_pair()
            node._bridge = MagicMock()
            node._bridge.imgmsg_to_cv2.side_effect = [left, right]

            node._on_stereo_pair(left_msg, right_msg)

            assert node._last_combined_frame.shape[1] == 20  # 10 + 10, no resize
        finally:
            _teardown_node(node)
