"""
Behavioral tests for CameraNode's hang-watchdog fail-fast behavior.

This is the one file previously missing entirely from the suite —
exactly where the audited race lived (the watchdog used to call
`camera.release()` from the ROS executor thread while a capture thread
was still blocked inside `capture()` on the same underlying driver
object). These tests construct a real (but hardware-free) CameraNode
via rclpy and confirm the watchdog now terminates the process instead
of touching the driver.
"""

import logging
from unittest.mock import MagicMock, mock_open, patch

import pytest
import rclpy

from mp01_camera.camera_manager import CameraManager
from mp01_camera.camera_node import CameraNode, _DOMAIN_LOGGER_ROOT
from mp01_camera.camera_types import SplitMode
from mp01_camera.models.camera_status import CameraStatus
from mp01_camera.stereo_camera import StereoCamera, StereoCameraConfig


@pytest.fixture
def node():
    rclpy.init(args=[])
    n = CameraNode()
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


class TestHangWatchdogFailsFastInsteadOfTouchingDriver:
    def test_hung_capture_terminates_process_without_releasing_driver(self, node):
        fake_camera_manager = MagicMock()
        fake_camera_manager.get_status.return_value = {
            "front": CameraStatus(camera_name="front", interface="USBCamera"),
        }
        node._camera_manager = fake_camera_manager

        terminate_calls = []
        node._terminate = lambda code: terminate_calls.append(code)

        # Simulate a capture() call that has been blocked for longer
        # than the hang timeout.
        import time
        node._capture_started_at["front"] = time.monotonic() - (node._hang_timeout_s + 1.0)

        node._on_hang_watchdog_timer()

        assert terminate_calls == [1]
        # The critical regression: nothing here should ever reach into
        # a StereoCamera/driver instance during a hang. The fake manager
        # only had get_status() called (for the final diagnostic), never
        # get_camera()/release() — proving the fix doesn't touch the
        # driver from this thread at all.
        fake_camera_manager.get_camera.assert_not_called()
        fake_camera_manager.reinitialize.assert_not_called()

    def test_not_yet_timed_out_does_not_terminate(self, node):
        node._camera_manager = MagicMock()
        terminate_calls = []
        node._terminate = lambda code: terminate_calls.append(code)

        import time
        node._capture_started_at["front"] = time.monotonic()  # just started

        node._on_hang_watchdog_timer()

        assert terminate_calls == []

    def test_same_rig_not_reported_twice(self, node):
        fake_camera_manager = MagicMock()
        fake_camera_manager.get_status.return_value = {
            "front": CameraStatus(camera_name="front", interface="USBCamera"),
        }
        node._camera_manager = fake_camera_manager
        terminate_calls = []
        node._terminate = lambda code: terminate_calls.append(code)

        import time
        node._capture_started_at["front"] = time.monotonic() - (node._hang_timeout_s + 1.0)

        node._on_hang_watchdog_timer()
        node._on_hang_watchdog_timer()

        assert terminate_calls == [1]  # not [1, 1]


class TestHangWatchdogDoesNotDeadlockOnRealDriverHang:
    """
    End-to-end regression for the get_status() deadlock.

    TestHangWatchdogFailsFastInsteadOfTouchingDriver above proves the
    watchdog's *orchestration* is correct, but its `_camera_manager` is
    a MagicMock — `get_status()` returns instantly, so it never
    exercises the real lock a hung driver actually holds. This test
    wires a real CameraManager -> StereoCamera in front of a driver
    whose capture() is genuinely blocked in a background thread (the
    same shape as a wedged V4L2/USB read), so `_on_hang_watchdog_timer`
    -> `_publish_final_hang_diagnostic` -> `CameraManager.get_status()`
    goes through the real `StereoCamera.get_status()` and its
    `_driver_lock`. This is the one test that would catch a regression
    back to a blocking `with self._driver_lock:` in that method.
    """

    def test_terminates_promptly_with_a_real_hung_stereo_camera(self, node):
        import threading
        import time as time_module

        driver = MagicMock()
        driver.__class__.__name__ = "FakeDriver"
        driver.initialize.return_value = True
        driver.is_alive.return_value = True

        capture_started = threading.Event()
        release_hang = threading.Event()

        def hung_capture():
            capture_started.set()
            release_hang.wait(timeout=5.0)  # simulates a capture() that never returns
            return None

        driver.capture.side_effect = hung_capture

        config = StereoCameraConfig(name="front", split_mode=SplitMode.HORIZONTAL)
        stereo_camera = StereoCamera(config=config, driver=driver)
        stereo_camera.initialize()

        real_manager = CameraManager(config={"stereo_rigs": {}})
        real_manager._cameras["front"] = stereo_camera
        node._camera_manager = real_manager

        terminate_calls = []
        node._terminate = lambda code: terminate_calls.append(code)

        hung_thread = threading.Thread(target=stereo_camera.capture, daemon=True)
        hung_thread.start()
        try:
            assert capture_started.wait(timeout=2.0), "capture() never started"

            node._capture_started_at["front"] = (
                time_module.monotonic() - (node._hang_timeout_s + 1.0)
            )

            start = time_module.monotonic()
            node._on_hang_watchdog_timer()
            elapsed = time_module.monotonic() - start

            assert elapsed < 1.0, (
                f"_on_hang_watchdog_timer blocked for {elapsed:.2f}s on a "
                "real hung StereoCamera — the get_status() deadlock is back."
            )
            assert terminate_calls == [1]
        finally:
            release_hang.set()
            hung_thread.join(timeout=2.0)


class TestReconnectIdentityLogging:
    """
    Regression coverage for Defect 1 in VALIDATION_LOG.md.

    A live hardware disconnect/reconnect cycle observed against real
    hardware showed `_capture_loop`'s reconnect path logging the same
    plain "[front] reconnected successfully." whether the reconnect
    found the originally-configured camera or silently fell back to a
    completely different physical device (device_name_match found no
    match). This must now be an explicit WARNING, not indistinguishable
    from a normal recovery.
    """

    def test_reconnect_with_unconfirmed_identity_warns_explicitly(self, node):
        import threading
        import time as time_module

        failing_driver = MagicMock()
        failing_driver.__class__.__name__ = "FakeDriver"
        failing_driver.initialize.return_value = True
        failing_driver.is_alive.return_value = True
        failing_driver.capture.return_value = None  # forces the reconnect path

        config = StereoCameraConfig(name="front", split_mode=SplitMode.HORIZONTAL)
        stereo_camera = StereoCamera(config=config, driver=failing_driver)
        stereo_camera.initialize()

        recovered_driver = MagicMock()
        recovered_driver.__class__.__name__ = "FakeDriver"
        recovered_driver.initialize.return_value = True
        recovered_driver.is_alive.return_value = True
        recovered_driver.device_name_match_confirmed = False  # the wrong-device case
        recovered_driver.capture.return_value = None

        real_manager = CameraManager(config={"stereo_rigs": {"front": {}}})
        real_manager._cameras["front"] = stereo_camera

        def fake_reinitialize(name):
            new_camera = StereoCamera(config=config, driver=recovered_driver)
            new_camera.initialize()
            real_manager._cameras[name] = new_camera
            return True

        real_manager.reinitialize = MagicMock(side_effect=fake_reinitialize)
        node._camera_manager = real_manager
        node._reconnect_after_s = 0.05
        node._image_publishers["front"] = MagicMock()

        logger = MagicMock()
        node.get_logger = MagicMock(return_value=logger)

        node._stop_capture.clear()
        t = threading.Thread(target=node._capture_loop, args=("front",), daemon=True)
        t.start()
        try:
            time_module.sleep(0.3)
        finally:
            node._stop_capture.set()
            t.join(timeout=2.0)

        warning_messages = [call.args[0] for call in logger.warning.call_args_list]
        assert any(
            "could not confirm this is the originally configured camera" in m
            for m in warning_messages
        ), f"expected explicit identity-unconfirmed warning, got: {warning_messages}"

        info_messages = [call.args[0] for call in logger.info.call_args_list]
        assert not any("reconnected successfully" in m for m in info_messages), (
            "an unconfirmed-identity reconnect must not use the plain "
            "success message"
        )

    def test_reconnect_with_confirmed_identity_uses_plain_success_message(self, node):
        import threading
        import time as time_module

        failing_driver = MagicMock()
        failing_driver.__class__.__name__ = "FakeDriver"
        failing_driver.initialize.return_value = True
        failing_driver.is_alive.return_value = True
        failing_driver.capture.return_value = None

        config = StereoCameraConfig(name="front", split_mode=SplitMode.HORIZONTAL)
        stereo_camera = StereoCamera(config=config, driver=failing_driver)
        stereo_camera.initialize()

        recovered_driver = MagicMock()
        recovered_driver.__class__.__name__ = "FakeDriver"
        recovered_driver.initialize.return_value = True
        recovered_driver.is_alive.return_value = True
        recovered_driver.device_name_match_confirmed = True  # same device recovered
        recovered_driver.capture.return_value = None

        real_manager = CameraManager(config={"stereo_rigs": {"front": {}}})
        real_manager._cameras["front"] = stereo_camera

        def fake_reinitialize(name):
            new_camera = StereoCamera(config=config, driver=recovered_driver)
            new_camera.initialize()
            real_manager._cameras[name] = new_camera
            return True

        real_manager.reinitialize = MagicMock(side_effect=fake_reinitialize)
        node._camera_manager = real_manager
        node._reconnect_after_s = 0.05
        node._image_publishers["front"] = MagicMock()

        logger = MagicMock()
        node.get_logger = MagicMock(return_value=logger)

        node._stop_capture.clear()
        t = threading.Thread(target=node._capture_loop, args=("front",), daemon=True)
        t.start()
        try:
            time_module.sleep(0.3)
        finally:
            node._stop_capture.set()
            t.join(timeout=2.0)

        info_messages = [call.args[0] for call in logger.info.call_args_list]
        assert any("reconnected successfully" in m for m in info_messages)


class TestConfigurableTimeouts:
    def test_parameters_override_class_defaults(self):
        rclpy.init(args=[
            "--ros-args",
            "-p", "reconnect_after_s:=2.5",
            "-p", "hang_timeout_s:=7.0",
        ])
        try:
            n = CameraNode()
            try:
                assert n._reconnect_after_s == 2.5
                assert n._hang_timeout_s == 7.0
            finally:
                n.destroy_node()
        finally:
            rclpy.shutdown()


class TestLoggingBridgeLifecycle:
    def test_destroy_node_removes_domain_logging_bridge(self):
        rclpy.init(args=[])
        logger = logging.getLogger(_DOMAIN_LOGGER_ROOT)
        before = len(logger.handlers)
        n = CameraNode()
        try:
            assert len(logger.handlers) == before + 1
        finally:
            n.destroy_node()
            rclpy.shutdown()

        assert len(logger.handlers) == before


class TestMainIgnoresSecondSigintDuringShutdown:
    """
    Regression coverage for a real bug found live against hardware.

    A second Ctrl-C landing while destroy_node() was blocked inside a
    capture thread's t.join(timeout=2.0) used to raise a second,
    uncaught KeyboardInterrupt straight through destroy_node() and out
    of main()'s finally block — aborting the process (observed as a
    SIGABRT, confirmed via `ps` showing zero survivors only because the
    OS killed it, not because cleanup ran) before camera.release() or
    rclpy.shutdown() ever executed. That left /dev/video0 held open by
    a process no longer responding to signals, and the next launch
    failed to reopen the camera. main() must set SIGINT to be ignored
    before cleanup starts, so a second signal can never interrupt it.
    """

    def test_sigint_is_ignored_before_destroy_node_is_called(self):
        import signal as signal_module
        from unittest.mock import patch

        calls = []
        fake_node = MagicMock()
        fake_node.destroy_node.side_effect = lambda: calls.append("destroy_node")

        with patch("mp01_camera.camera_node.rclpy.init"), \
                patch("mp01_camera.camera_node.CameraNode", return_value=fake_node), \
                patch("mp01_camera.camera_node.rclpy.spin", side_effect=KeyboardInterrupt), \
                patch("mp01_camera.camera_node.rclpy.ok", return_value=True), \
                patch("mp01_camera.camera_node.rclpy.shutdown") as fake_shutdown, \
                patch("mp01_camera.camera_node.signal.signal") as fake_signal:
            fake_signal.side_effect = lambda *a: calls.append(("signal", a))
            fake_shutdown.side_effect = lambda: calls.append("rclpy.shutdown")

            from mp01_camera.camera_node import main
            main(args=[])

        signal_call = ("signal", (signal_module.SIGINT, signal_module.SIG_IGN))
        assert signal_call in calls, (
            "main() never set SIGINT to be ignored before cleanup"
        )
        assert calls.index(signal_call) < calls.index("destroy_node"), (
            "SIGINT must be ignored BEFORE destroy_node() starts, not after"
        )
        assert "rclpy.shutdown" in calls, (
            "rclpy.shutdown() must still run after destroy_node()"
        )


class TestUdpBufferWarning:
    """
    Regression coverage for a real bug found live against hardware.

    A subscriber whose socket only gets the OS default UDP buffer
    (~208KB, well under a single ~900KB frame at this package's
    default resolution) silently loses data — confirmed via
    `ros2 topic echo` reporting "A message was lost!!!" repeatedly,
    and `ros2 topic hz` showing a rate far below (and far less stable
    than) the verified 60fps capture/publish rate, even though this
    node's own diagnostics — which never depend on delivery, only on
    local capture succeeding — stayed clean the whole time. This node
    can't fix another process's socket, but it can warn loudly at
    startup so an operator isn't left guessing why `topic hz`
    disagrees with the diagnostics this node reports.
    """

    def test_warns_when_default_buffer_smaller_than_one_frame(self, node):
        config = {
            "stereo_rigs": {"front": {"enabled": True, "width": 640, "height": 480}}
        }
        logger = MagicMock()
        node.get_logger = MagicMock(return_value=logger)

        with patch("builtins.open", mock_open(read_data="212992\n")):
            node._warn_if_udp_buffers_too_small(config)

        logger.warning.assert_called_once()
        assert "rmem_default" in logger.warning.call_args[0][0]

    def test_no_warning_when_buffer_is_adequate(self, node):
        config = {
            "stereo_rigs": {"front": {"enabled": True, "width": 640, "height": 480}}
        }
        logger = MagicMock()
        node.get_logger = MagicMock(return_value=logger)

        with patch("builtins.open", mock_open(read_data="4194304\n")):
            node._warn_if_udp_buffers_too_small(config)

        logger.warning.assert_not_called()

    def test_no_warning_when_no_rigs_enabled(self, node):
        config = {
            "stereo_rigs": {"front": {"enabled": False, "width": 640, "height": 480}}
        }
        logger = MagicMock()
        node.get_logger = MagicMock(return_value=logger)

        with patch("builtins.open", mock_open(read_data="212992\n")):
            node._warn_if_udp_buffers_too_small(config)

        logger.warning.assert_not_called()

    def test_missing_proc_file_does_not_raise(self, node):
        config = {
            "stereo_rigs": {"front": {"enabled": True, "width": 640, "height": 480}}
        }

        with patch("builtins.open", side_effect=OSError("no such file")):
            node._warn_if_udp_buffers_too_small(config)  # must not raise
