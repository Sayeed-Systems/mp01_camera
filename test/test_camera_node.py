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
from unittest.mock import MagicMock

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
