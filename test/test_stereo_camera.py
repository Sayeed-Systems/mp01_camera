"""
Behavioral tests for StereoCamera.

Covers split-mode normalization, drop accounting, and lifecycle
delegation to the underlying driver.
"""

from unittest.mock import MagicMock

import numpy as np

from mp01_camera.camera_types import SplitMode
from mp01_camera.stereo_camera import StereoCamera, StereoCameraConfig


def _make_camera(split_mode=SplitMode.HORIZONTAL):
    driver = MagicMock()
    driver.__class__.__name__ = "FakeDriver"
    config = StereoCameraConfig(name="front", split_mode=split_mode)
    camera = StereoCamera(config=config, driver=driver)
    return camera, driver


class TestInitializeAndRelease:
    def test_initialize_success_updates_status(self):
        camera, driver = _make_camera()
        driver.initialize.return_value = True
        driver.is_alive.return_value = True

        assert camera.initialize() is True
        status = camera.get_status()
        assert status.connected is True
        assert status.initialized is True
        assert status.streaming is True
        assert status.healthy is True

    def test_initialize_failure_updates_status(self):
        camera, driver = _make_camera()
        driver.initialize.return_value = False
        driver.is_alive.return_value = False

        assert camera.initialize() is False
        status = camera.get_status()
        assert status.connected is False
        assert status.healthy is False

    def test_release_delegates_and_clears_status(self):
        camera, driver = _make_camera()
        driver.initialize.return_value = True
        camera.initialize()

        camera.release()
        driver.is_alive.return_value = False

        driver.release.assert_called_once()
        status = camera.get_status()
        assert status.streaming is False
        assert status.connected is False


class TestCaptureNormalization:
    def test_horizontal_split(self):
        camera, driver = _make_camera(SplitMode.HORIZONTAL)
        combined = np.zeros((100, 200, 3), dtype=np.uint8)
        combined[:, :100] = 1  # left half
        combined[:, 100:] = 2  # right half
        driver.capture.return_value = combined

        frame = camera.capture()

        assert frame is not None
        assert frame.left_image.shape == (100, 100, 3)
        assert frame.right_image.shape == (100, 100, 3)
        assert (frame.left_image == 1).all()
        assert (frame.right_image == 2).all()

    def test_vertical_split(self):
        camera, driver = _make_camera(SplitMode.VERTICAL)
        combined = np.zeros((100, 200, 3), dtype=np.uint8)
        combined[:50, :] = 1  # top half
        combined[50:, :] = 2  # bottom half
        driver.capture.return_value = combined

        frame = camera.capture()

        assert frame is not None
        assert frame.left_image.shape == (50, 200, 3)
        assert frame.right_image.shape == (50, 200, 3)
        assert (frame.left_image == 1).all()
        assert (frame.right_image == 2).all()

    def test_driver_supplies_tuple_directly(self):
        camera, driver = _make_camera()
        left = np.ones((10, 10, 3), dtype=np.uint8)
        right = np.full((10, 10, 3), 2, dtype=np.uint8)
        driver.capture.return_value = (left, right)

        frame = camera.capture()

        assert frame is not None
        assert (frame.left_image == left).all()
        assert (frame.right_image == right).all()

    def test_driver_returns_none_counts_as_dropped(self):
        camera, driver = _make_camera()
        driver.capture.return_value = None

        frame = camera.capture()

        assert frame is None
        assert camera.get_status().dropped_frames == 1

    def test_malformed_tuple_counts_as_dropped(self):
        camera, driver = _make_camera()
        driver.capture.return_value = (np.zeros((5, 5)),)  # wrong arity

        frame = camera.capture()

        assert frame is None
        assert camera.get_status().dropped_frames == 1

    def test_successful_capture_increments_frame_count(self):
        camera, driver = _make_camera()
        combined = np.zeros((10, 20, 3), dtype=np.uint8)
        driver.capture.return_value = combined

        camera.capture()
        camera.capture()

        assert camera.get_status().frame_count == 2
        assert camera.get_status().dropped_frames == 0

    def test_frame_ids_increment(self):
        camera, driver = _make_camera()
        driver.capture.return_value = np.zeros((10, 20, 3), dtype=np.uint8)

        first = camera.capture()
        second = camera.capture()

        assert second.frame_id == first.frame_id + 1


class TestCalibration:
    def test_set_and_get_calibration(self):
        camera, _ = _make_camera()
        assert camera.get_calibration() is None

        sentinel = object()
        camera.set_calibration(sentinel)
        assert camera.get_calibration() is sentinel


class TestQueries:
    def test_is_alive_delegates_to_driver(self):
        camera, driver = _make_camera()
        driver.is_alive.return_value = True
        assert camera.is_alive() is True
        driver.is_alive.return_value = False
        assert camera.is_alive() is False

    def test_get_camera_name(self):
        camera, _ = _make_camera()
        assert camera.get_camera_name() == "front"


class TestStatusSnapshotSafety:
    """
    get_status() must return an independent snapshot.

    Not a live reference — capture() runs on the rig's own thread and keeps
    mutating the same internal CameraStatus object, so a caller on any
    other thread must not be able to observe a half-updated object or
    accidentally corrupt internal state via the object it was handed.
    """

    def test_returned_status_is_not_the_internal_instance(self):
        camera, driver = _make_camera()
        driver.is_alive.return_value = True

        status = camera.get_status()
        status.frame_count = 99999  # mutate the caller's copy

        status_again = camera.get_status()
        assert status_again.frame_count != 99999

    def test_status_reflects_latest_capture_after_snapshot(self):
        camera, driver = _make_camera()
        driver.is_alive.return_value = True
        driver.capture.return_value = np.zeros((10, 20, 3), dtype=np.uint8)

        before = camera.get_status()
        assert before.frame_count == 0

        camera.capture()

        after = camera.get_status()
        assert after.frame_count == 1
        assert before.frame_count == 0  # the earlier snapshot is untouched


class TestMalformedFrameHandling:
    """
    A malformed frame must be dropped, not raised.

    A driver returning something that isn't a valid ndarray/tuple must
    be treated as a dropped frame, not raise — this is the defensive
    guard closing a real crash found in the engineering audit: a
    corrupted frame reaching _normalize() with too few dimensions used
    to raise IndexError uncaught, silently killing the capture thread.
    """

    def test_1d_array_is_treated_as_dropped_not_raised(self):
        camera, driver = _make_camera()
        driver.capture.return_value = np.zeros(10, dtype=np.uint8)  # ndim == 1

        frame = camera.capture()

        assert frame is None
        assert camera.get_status().dropped_frames == 1

    def test_non_ndarray_non_tuple_is_treated_as_dropped_not_raised(self):
        camera, driver = _make_camera()
        driver.capture.return_value = "not an image"

        frame = camera.capture()

        assert frame is None
        assert camera.get_status().dropped_frames == 1
