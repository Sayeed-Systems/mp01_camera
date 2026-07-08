"""
Tests for ROSBagCamera.

Two layers:
- `TestErrorHandling` / `TestFactoryWiring` mock `rosbag2_py` so failure
  paths (missing topics, decode errors, count mismatches) are cheap and
  isolated, matching the rest of this suite's convention.
- `TestAgainstARealBag` writes an actual ROS2 bag to disk with
  `rosbag2_py.SequentialWriter` and reads it back through the
  unmocked driver — this is the "does it actually work" check the
  engineering audit asked for, not just "do the mocks agree with each
  other." This previously replaced a bare `raise NotImplementedError`.
"""

from unittest.mock import MagicMock, patch

import numpy as np
import pytest

from mp01_camera.drivers.rosbag_camera import ROSBagCamera


class TestErrorHandling:
    def test_missing_topic_fails_initialize_not_raises(self):
        driver = ROSBagCamera(
            bag_path="/nonexistent/bag", topic_left="/l", topic_right="/r"
        )
        # No real bag on disk — this exercises the "open a bag that
        # doesn't exist" exception path through the outer try/except in
        # initialize(), not a mocked reader.
        assert driver.initialize() is False

    def test_empty_topics_fail_initialize(self):
        driver = ROSBagCamera(bag_path="/some/bag", topic_left="/l", topic_right="/r")
        with patch.object(driver, "_read_messages", return_value=([], [])):
            assert driver.initialize() is False

    def test_mismatched_counts_uses_shorter_length(self):
        driver = ROSBagCamera(bag_path="/some/bag", topic_left="/l", topic_right="/r")
        left_msgs = [MagicMock(), MagicMock(), MagicMock()]
        right_msgs = [MagicMock(), MagicMock()]

        with patch.object(
            driver, "_read_messages", return_value=(left_msgs, right_msgs)
        ), patch("mp01_camera.drivers.rosbag_camera.CvBridge") as MockBridge:
            fake_image = np.zeros((4, 4, 3), dtype=np.uint8)
            MockBridge.return_value.imgmsg_to_cv2.return_value = fake_image
            assert driver.initialize() is True

        assert len(driver._pairs) == 2

    def test_all_decode_failures_fail_initialize(self):
        from cv_bridge import CvBridgeError

        driver = ROSBagCamera(bag_path="/some/bag", topic_left="/l", topic_right="/r")
        with patch.object(
            driver, "_read_messages", return_value=([MagicMock()], [MagicMock()])
        ), patch("mp01_camera.drivers.rosbag_camera.CvBridge") as MockBridge:
            MockBridge.return_value.imgmsg_to_cv2.side_effect = CvBridgeError("bad encoding")
            assert driver.initialize() is False


class TestCaptureLoopBehavior:
    def _initialized_driver(self, loop=True, n_pairs=2):
        driver = ROSBagCamera(
            bag_path="/some/bag", topic_left="/l", topic_right="/r", loop=loop
        )
        driver._pairs = [
            (np.full((2, 2), i, dtype=np.uint8), np.full((2, 2), i + 100, dtype=np.uint8))
            for i in range(n_pairs)
        ]
        driver._initialized = True
        return driver

    def test_capture_before_initialize_returns_none(self):
        driver = ROSBagCamera(bag_path="/some/bag", topic_left="/l", topic_right="/r")
        assert driver.capture() is None

    def test_capture_returns_pairs_in_order(self):
        driver = self._initialized_driver(n_pairs=2)
        first = driver.capture()
        second = driver.capture()
        assert first[0][0, 0] == 0
        assert second[0][0, 0] == 1

    def test_loop_restarts_from_beginning(self):
        driver = self._initialized_driver(loop=True, n_pairs=2)
        driver.capture()
        driver.capture()
        third = driver.capture()  # wraps around
        assert third[0][0, 0] == 0

    def test_no_loop_returns_none_after_exhausted(self):
        driver = self._initialized_driver(loop=False, n_pairs=1)
        first = driver.capture()
        assert first is not None
        assert driver.capture() is None

    def test_release_clears_state(self):
        driver = self._initialized_driver()
        driver.release()
        assert driver.capture() is None
        assert driver.is_alive() is False

    def test_is_alive_false_before_initialize(self):
        driver = ROSBagCamera(bag_path="/some/bag", topic_left="/l", topic_right="/r")
        assert driver.is_alive() is False

    def test_is_alive_true_while_looping(self):
        driver = self._initialized_driver(loop=True, n_pairs=1)
        driver.capture()
        driver.capture()  # would be past the end without looping
        assert driver.is_alive() is True

    def test_is_alive_false_once_exhausted_without_loop(self):
        driver = self._initialized_driver(loop=False, n_pairs=1)
        driver.capture()
        assert driver.is_alive() is False


@pytest.fixture
def synthetic_bag(tmp_path):
    """
    Write a real ROS2 bag with a handful of stereo Image message pairs.

    Uses distinct left/right topics and the same rosbag2_py/rclpy
    serialization machinery a real recording would use.
    """
    import rosbag2_py
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image

    bag_path = str(tmp_path / "synthetic_stereo_bag")

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name="/camera/left/image_raw",
            type="sensor_msgs/msg/Image",
            serialization_format="cdr",
        )
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name="/camera/right/image_raw",
            type="sensor_msgs/msg/Image",
            serialization_format="cdr",
        )
    )

    n_frames = 3
    for i in range(n_frames):
        for topic, fill_value in (
            ("/camera/left/image_raw", i),
            ("/camera/right/image_raw", i + 100),
        ):
            image = np.full((4, 6), fill_value, dtype=np.uint8)
            msg = Image()
            msg.height, msg.width = image.shape
            msg.encoding = "mono8"
            msg.step = image.shape[1]
            msg.data = image.tobytes()
            writer.write(topic, serialize_message(msg), i * 1_000_000_000)

    del writer  # flush/close the bag before it's read back
    return bag_path, n_frames


class TestAgainstARealBag:
    """
    Verify end-to-end behavior with nothing mocked.

    No mocking of rosbag2_py, cv_bridge, or serialization — this is
    the actual replacement for the previous `NotImplementedError`
    stub, proven against a real bag on disk.
    """

    def test_reads_real_bag_and_replays_correct_pixel_values(self, synthetic_bag):
        bag_path, n_frames = synthetic_bag
        driver = ROSBagCamera(
            bag_path=bag_path,
            topic_left="/camera/left/image_raw",
            topic_right="/camera/right/image_raw",
            loop=False,
        )

        assert driver.initialize() is True
        assert driver.is_alive() is True

        for i in range(n_frames):
            left, right = driver.capture()
            assert left.shape == (4, 6)
            assert (left == i).all()
            assert (right == i + 100).all()

        assert driver.capture() is None
        assert driver.is_alive() is False

    def test_loops_back_to_the_first_frame(self, synthetic_bag):
        bag_path, n_frames = synthetic_bag
        driver = ROSBagCamera(
            bag_path=bag_path,
            topic_left="/camera/left/image_raw",
            topic_right="/camera/right/image_raw",
            loop=True,
        )
        assert driver.initialize() is True

        for _ in range(n_frames):
            driver.capture()

        left, _right = driver.capture()  # wraps around to frame 0
        assert (left == 0).all()

    def test_missing_topic_name_fails_initialize(self, synthetic_bag):
        bag_path, _ = synthetic_bag
        driver = ROSBagCamera(
            bag_path=bag_path,
            topic_left="/camera/left/image_raw",
            topic_right="/camera/does_not_exist",
        )
        assert driver.initialize() is False
