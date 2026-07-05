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

from mp01_camera.image_publisher import ImagePublisher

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
        """Left/right eyes are numpy views from splitting a combined frame
        (non-contiguous for the right half) — the conversion must not
        silently truncate or misorder that data."""
        combined = np.arange(10 * 20 * 3, dtype=np.uint8).reshape(10, 20, 3)
        right_half = combined[:, 10:]  # non-contiguous view

        msg = publisher._to_image_msg(right_half, "front_right_optical", stamp=_STAMP)

        assert bytes(msg.data) == right_half.tobytes()
