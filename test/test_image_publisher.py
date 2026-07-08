"""
Regression test for ImagePublisher's image-to-message conversion.

Guards against reintroducing a ~250x throughput regression: assigning raw
`bytes` to a rclpy `uint8[]` message field goes through a slow pure-Python
per-element validator, while `array.array('B', ...)` hits a fast path.
Measured live: this cost the real capture->publish loop ~140ms/frame
(~6.5 fps) versus ~7ms/frame (~40+ fps) once fixed.
"""

import array
from unittest.mock import MagicMock

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from rclpy.qos import ReliabilityPolicy

from mp01_camera.image_publisher import ImagePublisher
from mp01_camera.models.stereo_frame import StereoFrame

_STAMP = Time()


@pytest.fixture
def publisher():
    node = MagicMock()
    node.create_publisher.return_value = MagicMock()
    return ImagePublisher(
        node=node,
        camera_name="front",
        topic_namespace="/camera/front",
        frame_id_left="front_left_optical",
        frame_id_right="front_right_optical",
    )


class TestImageMessageConversion:
    def test_data_field_is_array_not_raw_bytes(self, publisher):
        image = np.zeros((10, 20, 3), dtype=np.uint8)
        msg = publisher._to_image_msg(image, "front_left_optical", stamp=_STAMP)

        assert isinstance(msg.data, array.array)
        assert msg.data.typecode == "B"

    def test_data_content_matches_source_image(self, publisher):
        image = np.arange(10 * 20 * 3, dtype=np.uint8).reshape(10, 20, 3)
        msg = publisher._to_image_msg(image, "front_left_optical", stamp=_STAMP)

        assert bytes(msg.data) == image.tobytes()

    def test_bgr_dimensions_and_encoding(self, publisher):
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        msg = publisher._to_image_msg(image, "front_left_optical", stamp=_STAMP)

        assert msg.height == 480
        assert msg.width == 640
        assert msg.encoding == "bgr8"
        assert msg.step == 640 * 3

    def test_mono_encoding(self, publisher):
        image = np.zeros((480, 640), dtype=np.uint8)
        msg = publisher._to_image_msg(image, "front_left_optical", stamp=_STAMP)

        assert msg.encoding == "mono8"
        assert msg.step == 640

    def test_bgra_encoding(self, publisher):
        image = np.zeros((480, 640, 4), dtype=np.uint8)
        msg = publisher._to_image_msg(image, "front_left_optical", stamp=_STAMP)

        assert msg.encoding == "bgra8"
        assert msg.step == 640 * 4

    def test_non_contiguous_slice_survives_conversion(self, publisher):
        """
        Verify a non-contiguous numpy view survives conversion.

        Left/right eyes are numpy views from splitting a combined frame
        (non-contiguous for the right half) — the conversion must not
        silently truncate or misorder that data.
        """
        combined = np.arange(10 * 20 * 3, dtype=np.uint8).reshape(10, 20, 3)
        right_half = combined[:, 10:]  # non-contiguous view

        msg = publisher._to_image_msg(right_half, "front_right_optical", stamp=_STAMP)

        assert bytes(msg.data) == right_half.tobytes()

    def test_unexpected_channel_count_raises_instead_of_mislabeling(self, publisher):
        """
        Verify an unrecognized channel count raises instead of mislabeling.

        Previously any shape not matching ndim==2 or channels==4 fell
        through to a hardcoded bgr8 default — a single-channel 3D array
        (h, w, 1), which no current driver emits but nothing prevents a
        future one from producing, would be mislabeled as bgr8 with a
        `step` three times too large for its actual data. Raising here
        (caught by camera_node's existing publish-failure handler) is
        safer than silently publishing a corrupt Image message.
        """
        image = np.zeros((480, 640, 2), dtype=np.uint8)  # not 1, 3, or 4
        with pytest.raises(ValueError):
            publisher._to_image_msg(image, "front_left_optical", stamp=_STAMP)

    def test_single_channel_3d_array_is_mono8(self, publisher):
        image = np.zeros((480, 640, 1), dtype=np.uint8)
        msg = publisher._to_image_msg(image, "front_left_optical", stamp=_STAMP)

        assert msg.encoding == "mono8"
        assert msg.step == 640


class TestTimestampFromFrame:
    """
    Verify the published header stamp comes from frame capture time.

    It must come from when the frame was captured, not from whenever
    `publish()` happens to run — see the engineering audit finding
    that `get_clock().now()` at publish time silently discarded the
    already-computed `StereoFrame.timestamp`, biasing every downstream
    consumer's notion of "when this frame was taken" by the
    capture->publish pipeline latency.
    """

    def test_publish_uses_frame_timestamp_not_node_clock(self, publisher):
        left = np.zeros((10, 20, 3), dtype=np.uint8)
        right = np.zeros((10, 20, 3), dtype=np.uint8)
        frame = StereoFrame(
            camera_name="front", left_image=left, right_image=right,
            timestamp=1_700_000_123.5,
        )

        publisher.publish(frame)

        published_msg = publisher._pub_left.publish.call_args[0][0]
        assert published_msg.header.stamp.sec == 1_700_000_123
        assert published_msg.header.stamp.nanosec == 500_000_000
        # The node clock must never be consulted for the stamp.
        publisher._node.get_clock.assert_not_called()

    @pytest.mark.parametrize(
        "epoch_seconds,expected_sec,expected_nanosec",
        [
            (0.0, 0, 0),
            (10.0, 10, 0),
            (10.25, 10, 250_000_000),
            (10.999999999, 10, 999999999),
            (10.9999999999, 11, 0),  # rounds up into the next second
        ],
    )
    def test_stamp_from_epoch_conversion(
        self, epoch_seconds, expected_sec, expected_nanosec
    ):
        stamp = ImagePublisher._stamp_from_epoch(epoch_seconds)
        assert stamp.sec == expected_sec
        assert stamp.nanosec == expected_nanosec


class TestQosConfiguration:
    def test_defaults_to_best_effort(self):
        node = MagicMock()
        node.create_publisher.return_value = MagicMock()
        ImagePublisher(
            node=node, camera_name="front", topic_namespace="/camera/front",
            frame_id_left="l", frame_id_right="r",
        )

        qos_used = node.create_publisher.call_args_list[0][0][2]
        assert qos_used.reliability == ReliabilityPolicy.BEST_EFFORT

    def test_reliable_can_be_selected_explicitly(self):
        node = MagicMock()
        node.create_publisher.return_value = MagicMock()
        ImagePublisher(
            node=node, camera_name="front", topic_namespace="/camera/front",
            frame_id_left="l", frame_id_right="r", qos_reliability="reliable",
        )

        qos_used = node.create_publisher.call_args_list[0][0][2]
        assert qos_used.reliability == ReliabilityPolicy.RELIABLE

    def test_unknown_reliability_falls_back_to_best_effort_with_warning(self):
        node = MagicMock()
        node.create_publisher.return_value = MagicMock()
        ImagePublisher(
            node=node, camera_name="front", topic_namespace="/camera/front",
            frame_id_left="l", frame_id_right="r", qos_reliability="bogus",
        )

        qos_used = node.create_publisher.call_args_list[0][0][2]
        assert qos_used.reliability == ReliabilityPolicy.BEST_EFFORT
        node.get_logger.return_value.warning.assert_called_once()
