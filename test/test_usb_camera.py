"""
Behavioral tests for USBCamera.

Exercises the driver against a mocked cv2.VideoCapture — no real
hardware required.
"""

from unittest.mock import MagicMock, mock_open, patch

import cv2
import numpy as np

from mp01_camera.drivers.usb_camera import USBCamera, _resolve_device_index_by_name


def _mock_cap(opened=True, width=1280, height=480, fps=60.0):
    cap = MagicMock()
    cap.isOpened.return_value = opened

    values = {
        cv2.CAP_PROP_FRAME_WIDTH: float(width),
        cv2.CAP_PROP_FRAME_HEIGHT: float(height),
        cv2.CAP_PROP_FPS: fps,
    }
    cap.get.side_effect = lambda prop: values.get(prop, 0.0)
    return cap


class TestInitialize:
    def test_success_matches_requested_resolution(self):
        cap = _mock_cap(width=1280, height=480)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver.initialize() is True

        assert driver.actual_width == 1280
        assert driver.actual_height == 480
        assert driver.resolution == (1280, 480)

    def test_buffer_size_is_set_to_two(self):
        """
        Verify the capture buffer is set to the shallow-but-not-1 size of 2.

        BUFFERSIZE=1 was the original choice (maximally shallow, to
        avoid a transient downstream stall ever playing back as a burst
        of stale frames) but measured live against real hardware it
        exactly halved achievable throughput — negotiated 60fps only
        ever sustained ~30fps, because capture and V4L2 buffer readout
        can't overlap with just one buffer. BUFFERSIZE=2 restores full
        throughput at the cost of at most one extra frame of possible
        staleness under a downstream stall — see usb_camera.py and
        BENCHMARKS.md for the measured before/after.
        """
        cap = _mock_cap(width=1280, height=480)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver.initialize() is True

        cap.set.assert_any_call(cv2.CAP_PROP_BUFFERSIZE, 2)

    def test_device_not_opened_returns_false(self):
        cap = _mock_cap(opened=False)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                open_retry_attempts=1,  # exercised on its own in TestOpenRetry
            )
            assert driver.initialize() is False
        assert driver.is_alive() is False

    def test_zero_size_negotiation_returns_false(self):
        cap = _mock_cap(width=0, height=0)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver.initialize() is False
        cap.release.assert_called_once()

    def test_mismatched_resolution_still_succeeds(self):
        """
        A negotiated-size mismatch must warn, not fail.

        Real UVC hardware often negotiates a different size than
        requested (e.g. MJPG mode rounding).
        """
        cap = _mock_cap(width=640, height=240)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver.initialize() is True
        assert driver.actual_width == 640
        assert driver.actual_height == 240

    def test_cv2_error_during_open_is_caught(self):
        with patch("cv2.VideoCapture", side_effect=cv2.error("boom")):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver.initialize() is False
        assert driver.is_alive() is False

    def test_severe_fps_shortfall_warns(self):
        """
        Verify a severe fps shortfall is logged loudly.

        A silent codec fallback (MJPG rejected -> camera drops to YUYV)
        often shows up only as a large fps shortfall, not an open
        failure — this must be loud (WARNING), not buried at INFO,
        since it's a real perception-rate regression a bench test could
        easily miss.

        Asserts against the module `logger` directly rather than
        `caplog` — `caplog` does not capture records in this
        environment's pytest/plugin combination (verified
        independently), so asserting on the logger call is reliable
        where `caplog` is not.
        """
        cap = _mock_cap(width=1280, height=480, fps=15.0)
        with patch("cv2.VideoCapture", return_value=cap), \
             patch("mp01_camera.drivers.usb_camera.logger") as mock_logger:
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver.initialize() is True

        messages = [call.args[0] for call in mock_logger.warning.call_args_list]
        assert any("codec fallback" in msg for msg in messages)

    def test_minor_fps_rounding_does_not_warn(self):
        cap = _mock_cap(width=1280, height=480, fps=59.9)
        with patch("cv2.VideoCapture", return_value=cap), \
             patch("mp01_camera.drivers.usb_camera.logger") as mock_logger:
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver.initialize() is True

        messages = [call.args[0] for call in mock_logger.warning.call_args_list]
        assert not any("codec fallback" in msg for msg in messages)


class TestOpenRetry:
    """
    A transiently-busy device should be retried, not failed immediately.

    A device just released by an exiting process can take a brief moment
    to actually become available again (e.g. immediately relaunching
    camera_node right after a clean Ctrl-C of a previous run). Retrying
    a few times absorbs that race instead of failing on the first try.
    """

    def test_succeeds_after_transient_busy(self):
        busy = _mock_cap(opened=False)
        healthy = _mock_cap(opened=True)

        with patch("cv2.VideoCapture", side_effect=[busy, busy, healthy]), \
             patch("mp01_camera.drivers.usb_camera.time.sleep") as mock_sleep:
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                open_retry_attempts=3, open_retry_delay_s=0.5,
            )
            assert driver.initialize() is True

        assert mock_sleep.call_count == 2  # slept between attempts 1->2 and 2->3
        busy.release.assert_called()

    def test_gives_up_after_exhausting_retries(self):
        busy = _mock_cap(opened=False)

        with patch("cv2.VideoCapture", return_value=busy) as mock_ctor, \
             patch("mp01_camera.drivers.usb_camera.time.sleep") as mock_sleep:
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                open_retry_attempts=3, open_retry_delay_s=0.5,
            )
            assert driver.initialize() is False

        assert mock_ctor.call_count == 3
        assert mock_sleep.call_count == 2  # never sleeps after the final attempt

    def test_cv2_error_aborts_immediately_without_retry(self):
        with patch("cv2.VideoCapture", side_effect=cv2.error("boom")) as mock_ctor, \
             patch("mp01_camera.drivers.usb_camera.time.sleep") as mock_sleep:
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                open_retry_attempts=3,
            )
            assert driver.initialize() is False

        assert mock_ctor.call_count == 1  # a real exception is not "transiently busy"
        mock_sleep.assert_not_called()

    def test_single_attempt_configuration_never_retries(self):
        busy = _mock_cap(opened=False)

        with patch("cv2.VideoCapture", return_value=busy) as mock_ctor:
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                open_retry_attempts=1,
            )
            assert driver.initialize() is False

        assert mock_ctor.call_count == 1


class TestCapture:
    def test_before_initialize_returns_none(self):
        driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
        assert driver.capture() is None

    def test_successful_read_returns_frame(self):
        cap = _mock_cap()
        frame = np.zeros((480, 1280, 3), dtype=np.uint8)
        cap.read.return_value = (True, frame)

        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            driver.initialize()
            result = driver.capture()

        assert result is frame

    def test_failed_read_returns_none(self):
        cap = _mock_cap()
        cap.read.return_value = (False, None)

        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            driver.initialize()
            assert driver.capture() is None

    def test_cv2_error_during_read_is_caught(self):
        cap = _mock_cap()
        cap.read.side_effect = cv2.error("device disconnected")

        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            driver.initialize()
            assert driver.capture() is None


class TestReleaseAndIsAlive:
    def test_release_clears_capture_handle(self):
        cap = _mock_cap()
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            driver.initialize()
            driver.release()

        cap.release.assert_called_once()
        assert driver.is_alive() is False
        assert driver.capture() is None

    def test_is_alive_reflects_cap_state(self):
        cap = _mock_cap(opened=True)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            driver.initialize()
            assert driver.is_alive() is True

            cap.isOpened.return_value = False
            assert driver.is_alive() is False

    def test_is_alive_survives_cv2_error(self):
        cap = _mock_cap(opened=True)
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            driver.initialize()

            cap.isOpened.side_effect = cv2.error("no such device")
            assert driver.is_alive() is False


class TestDeviceNameResolution:
    """
    Cover device_name_match resolving to the right physical camera.

    `device_index` is a raw USB enumeration order, not a stable
    identity — a hub renumbering or another camera plugged in first can
    silently shift it. `device_name_match` looks up the actual physical
    device by its kernel-reported name instead, so the rig keeps finding
    the *right* camera even if its index moves.
    """

    @staticmethod
    def _mock_sys_v4l2(names_by_index):
        """Patch glob+open to simulate /sys/class/video4linux/videoN/name."""
        paths = [
            f"/sys/class/video4linux/video{i}/name" for i in names_by_index
        ]

        def fake_open(path, *args, **kwargs):
            index = int(path.split("video4linux/video")[1].split("/")[0])
            return mock_open(read_data=names_by_index[index] + "\n")(path)

        return patch("glob.glob", return_value=paths), patch(
            "builtins.open", side_effect=fake_open
        )

    def test_empty_match_returns_fallback_without_scanning(self):
        with patch("glob.glob") as mock_glob:
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver._device_name_match == ""

        cap = _mock_cap()
        with patch("cv2.VideoCapture", return_value=cap) as ctor:
            driver.initialize()
        mock_glob.assert_not_called()
        ctor.assert_called_once_with(0, cv2.CAP_V4L2)

    def test_match_resolves_to_correct_index(self):
        names = {
            0: "HP TrueVision HD Camera",
            1: "3D Global Shutter Camera",
        }
        glob_patch, open_patch = self._mock_sys_v4l2(names)
        cap = _mock_cap()

        with glob_patch, open_patch, patch(
            "cv2.VideoCapture", return_value=cap
        ) as ctor:
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                device_name_match="3D Global Shutter Camera",
            )
            assert driver.initialize() is True

        ctor.assert_called_once_with(1, cv2.CAP_V4L2)

    def test_no_match_falls_back_to_configured_index(self):
        names = {0: "Some Other Camera"}
        glob_patch, open_patch = self._mock_sys_v4l2(names)
        cap = _mock_cap()

        with glob_patch, open_patch, patch(
            "cv2.VideoCapture", return_value=cap
        ) as ctor:
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                device_name_match="Nonexistent Camera Name",
            )
            assert driver.initialize() is True

        ctor.assert_called_once_with(0, cv2.CAP_V4L2)

    def test_match_is_case_insensitive(self):
        names = {0: "3D GLOBAL SHUTTER CAMERA"}
        glob_patch, open_patch = self._mock_sys_v4l2(names)
        cap = _mock_cap()

        with glob_patch, open_patch, patch(
            "cv2.VideoCapture", return_value=cap
        ) as ctor:
            driver = USBCamera(
                device_index=5, width=1280, height=480, fps=60,
                device_name_match="global shutter",
            )
            assert driver.initialize() is True

        ctor.assert_called_once_with(0, cv2.CAP_V4L2)

    def test_matching_devices_are_considered_in_numeric_order(self):
        names = {
            10: "3D Global Shutter Camera",
            2: "3D Global Shutter Camera",
        }
        glob_patch, open_patch = self._mock_sys_v4l2(names)

        with glob_patch, open_patch:
            assert _resolve_device_index_by_name(
                "3D Global Shutter Camera", fallback_index=0
            ) == (2, True)

    def test_empty_match_reports_identity_confirmed(self):
        with patch("glob.glob"):
            index, matched = _resolve_device_index_by_name(
                "", fallback_index=0
            )
        assert index == 0
        assert matched is True

    def test_successful_match_reports_identity_confirmed(self):
        names = {0: "3D Global Shutter Camera"}
        glob_patch, open_patch = self._mock_sys_v4l2(names)

        with glob_patch, open_patch:
            index, matched = _resolve_device_index_by_name(
                "3D Global Shutter Camera", fallback_index=0
            )
        assert index == 0
        assert matched is True

    def test_no_match_reports_identity_unconfirmed(self):
        names = {0: "Some Other Camera"}
        glob_patch, open_patch = self._mock_sys_v4l2(names)

        with glob_patch, open_patch:
            index, matched = _resolve_device_index_by_name(
                "Nonexistent Camera Name", fallback_index=0
            )
        assert index == 0
        assert matched is False


class TestDeviceNameMatchConfirmedFlag:
    """
    Cover device_name_match_confirmed tracking across open attempts.

    `USBCamera.device_name_match_confirmed` must reflect the most recent
    open, so a reconnect after a hardware disconnect that silently falls
    back to a different physical camera is distinguishable from a normal
    reconnect to the same, name-confirmed device (see Defect 1 in
    VALIDATION_LOG.md — a live reconnect used to report "reconnected
    successfully" identically in both cases).
    """

    def test_defaults_true_when_no_name_match_configured(self):
        cap = _mock_cap()
        with patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(device_index=0, width=1280, height=480, fps=60)
            assert driver.initialize() is True
        assert driver.device_name_match_confirmed is True

    def test_true_when_name_match_succeeds(self):
        names = {0: "3D Global Shutter Camera"}
        glob_patch, open_patch = TestDeviceNameResolution._mock_sys_v4l2(names)
        cap = _mock_cap()

        with glob_patch, open_patch, patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                device_name_match="3D Global Shutter Camera",
            )
            assert driver.initialize() is True
        assert driver.device_name_match_confirmed is True

    def test_false_when_name_match_configured_but_not_found(self):
        names = {0: "Some Other Camera"}
        glob_patch, open_patch = TestDeviceNameResolution._mock_sys_v4l2(names)
        cap = _mock_cap()

        with glob_patch, open_patch, patch("cv2.VideoCapture", return_value=cap):
            driver = USBCamera(
                device_index=0, width=1280, height=480, fps=60,
                device_name_match="Nonexistent Camera",
            )
            assert driver.initialize() is True  # still opens — this is a fallback, not a failure
        assert driver.device_name_match_confirmed is False
