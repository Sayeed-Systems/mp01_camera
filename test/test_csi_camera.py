"""
Tests for CSICamera.

No Jetson/CSI hardware is available in this environment, so this
cannot verify real frame capture — see the prominent caveat in
csi_camera.py. What these tests do verify:

- The nvarguscamerasrc pipeline string is built correctly for a given
  configuration (sensor id, resolution, fps, flip method).
- `initialize()` fails cleanly (returns False, never raises) whether
  cv2 itself raises, or the pipeline simply fails to open — including
  one real (unmocked) attempt on this host, where `nvarguscamerasrc`
  genuinely doesn't exist, confirming the failure path this driver
  depends on for graceful degradation is real, not just mocked.
- capture()/release()/is_alive() delegate correctly, mirroring
  USBCamera's already-verified behavior for the same lifecycle shape.
"""

from unittest.mock import MagicMock, patch

import cv2
import numpy as np

from mp01_camera.drivers.csi_camera import CSICamera


class TestPipelineConstruction:
    def test_pipeline_includes_all_configured_values(self):
        driver = CSICamera(sensor_id=1, width=1280, height=480, fps=60, flip_method=2)
        pipeline = driver.build_pipeline()

        assert "nvarguscamerasrc sensor-id=1" in pipeline
        assert "width=(int)1280" in pipeline
        assert "height=(int)480" in pipeline
        assert "framerate=(fraction)60/1" in pipeline
        assert "flip-method=2" in pipeline
        assert "appsink" in pipeline

    def test_default_flip_method_is_zero(self):
        driver = CSICamera(sensor_id=0, width=640, height=480, fps=30)
        assert "flip-method=0" in driver.build_pipeline()


class TestInitializeFailsGracefully:
    def test_isopened_false_returns_false_not_raises(self):
        cap = MagicMock()
        cap.isOpened.return_value = False
        with patch("cv2.VideoCapture", return_value=cap):
            driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
            assert driver.initialize() is False
        cap.release.assert_called_once()
        assert driver.is_alive() is False

    def test_cv2_error_during_open_is_caught(self):
        with patch("cv2.VideoCapture", side_effect=cv2.error("boom")):
            driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
            assert driver.initialize() is False
        assert driver.is_alive() is False

    def test_real_gstreamer_open_with_no_nvargus_plugin_fails_cleanly(self):
        """
        Verify the real (unmocked) GStreamer failure path is clean.

        This host genuinely lacks `nvarguscamerasrc` (it's
        NVIDIA-proprietary, L4T-only). This proves the real OpenCV/
        GStreamer failure path — not a mock standing in for it —
        returns False instead of raising or hanging, which is exactly
        what `initialize()`'s error handling depends on.
        """
        driver = CSICamera(sensor_id=0, width=320, height=240, fps=30)
        assert driver.initialize() is False
        assert driver.is_alive() is False


class TestSuccessfulLifecycle:
    def test_success_sets_actual_dimensions(self):
        cap = MagicMock()
        cap.isOpened.return_value = True
        with patch("cv2.VideoCapture", return_value=cap):
            driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
            assert driver.initialize() is True

        assert driver.actual_width == 1280
        assert driver.actual_height == 480

    def test_capture_delegates_to_cap_read(self):
        cap = MagicMock()
        cap.isOpened.return_value = True
        frame = np.zeros((480, 1280, 3), dtype=np.uint8)
        cap.read.return_value = (True, frame)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
            driver.initialize()
            assert driver.capture() is frame

    def test_capture_before_initialize_returns_none(self):
        driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
        assert driver.capture() is None

    def test_failed_read_returns_none(self):
        cap = MagicMock()
        cap.isOpened.return_value = True
        cap.read.return_value = (False, None)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
            driver.initialize()
            assert driver.capture() is None

    def test_cv2_error_during_read_is_caught(self):
        cap = MagicMock()
        cap.isOpened.return_value = True
        cap.read.side_effect = cv2.error("device disconnected")
        with patch("cv2.VideoCapture", return_value=cap):
            driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
            driver.initialize()
            assert driver.capture() is None

    def test_release_clears_capture_handle(self):
        cap = MagicMock()
        cap.isOpened.return_value = True
        with patch("cv2.VideoCapture", return_value=cap):
            driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
            driver.initialize()
            driver.release()

        cap.release.assert_called_once()
        assert driver.is_alive() is False
        assert driver.capture() is None

    def test_is_alive_survives_cv2_error(self):
        cap = MagicMock()
        cap.isOpened.return_value = True
        with patch("cv2.VideoCapture", return_value=cap):
            driver = CSICamera(sensor_id=0, width=1280, height=480, fps=60)
            driver.initialize()

            cap.isOpened.side_effect = cv2.error("no such device")
            assert driver.is_alive() is False
