"""
ROSBag camera driver for MP-01.

Replays stereo image topics from a ROS2 bag file for offline
regression testing without hardware — the same role `DatasetCamera`
plays for plain image directories, but for a bag recorded from a real
run.

Expected bag topics
-------------------
topic_left  : sensor_msgs/Image
topic_right : sensor_msgs/Image
"""

import logging
from typing import List, Optional, Tuple

import numpy as np
from cv_bridge import CvBridge, CvBridgeError

from mp01_camera.camera_interfaces.camera_interface import CameraInterface

logger = logging.getLogger(__name__)


class ROSBagCamera(CameraInterface):
    """
    Replays stereo images from a ROS2 bag file.

    Constructor parameters
    ----------------------
    bag_path : str
        Filesystem path to the ROS2 bag directory.
    topic_left : str
        Image topic name for the left camera.
    topic_right : str
        Image topic name for the right camera.
    loop : bool
        Restart from the first frame when the bag is exhausted.

    Every left/right Image message pair in the bag is deserialized and
    decoded once, up front, in `initialize()` — the same
    load-everything-into-memory approach `DatasetCamera` uses. This is
    the right tradeoff for what this driver is actually for
    (bounded regression-test bags), not for arbitrarily large flight
    logs; a bag too large to fit in memory needs a streaming reader,
    which this is not.
    """

    def __init__(
        self,
        bag_path: str,
        topic_left: str,
        topic_right: str,
        loop: bool = True,
    ):
        self._bag_path = bag_path
        self._topic_left = topic_left
        self._topic_right = topic_right
        self._loop = loop

        self._pairs: List[Tuple[np.ndarray, np.ndarray]] = []
        self._index: int = 0
        self._initialized: bool = False

    def initialize(self) -> bool:
        try:
            left_msgs, right_msgs = self._read_messages()
        except Exception:
            logger.exception(
                "Failed to read bag '%s' (topics '%s' / '%s').",
                self._bag_path, self._topic_left, self._topic_right,
            )
            return False

        if not left_msgs or not right_msgs:
            logger.error(
                "Bag '%s' produced no messages on '%s' and/or '%s'.",
                self._bag_path, self._topic_left, self._topic_right,
            )
            return False

        if len(left_msgs) != len(right_msgs):
            logger.warning(
                "Bag '%s': %d left messages vs %d right messages — "
                "using the shorter count and pairing by arrival order.",
                self._bag_path, len(left_msgs), len(right_msgs),
            )

        bridge = CvBridge()
        pairs: List[Tuple[np.ndarray, np.ndarray]] = []
        for left_msg, right_msg in zip(left_msgs, right_msgs):
            try:
                left = bridge.imgmsg_to_cv2(left_msg, desired_encoding="passthrough")
                right = bridge.imgmsg_to_cv2(right_msg, desired_encoding="passthrough")
            except CvBridgeError:
                logger.exception(
                    "Bag '%s': failed to decode an Image message — "
                    "skipping that pair.", self._bag_path,
                )
                continue
            pairs.append((left, right))

        if not pairs:
            logger.error(
                "Bag '%s': every left/right pair failed to decode.",
                self._bag_path,
            )
            return False

        self._pairs = pairs
        self._index = 0
        self._initialized = True
        return True

    def _read_messages(self):
        """Deserialize every Image message on the left/right topics."""
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        storage_options = rosbag2_py.StorageOptions(uri=self._bag_path)
        converter_options = rosbag2_py.ConverterOptions("", "")
        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)

        type_by_topic = {
            info.name: info.type for info in reader.get_all_topics_and_types()
        }
        missing = [
            t for t in (self._topic_left, self._topic_right)
            if t not in type_by_topic
        ]
        if missing:
            raise ValueError(
                f"bag '{self._bag_path}' does not contain topic(s): "
                f"{', '.join(missing)}. Available topics: "
                f"{sorted(type_by_topic)}"
            )

        left_msg_cls = get_message(type_by_topic[self._topic_left])
        right_msg_cls = get_message(type_by_topic[self._topic_right])

        left_msgs = []
        right_msgs = []
        while reader.has_next():
            topic, data, _timestamp = reader.read_next()
            if topic == self._topic_left:
                left_msgs.append(deserialize_message(data, left_msg_cls))
            elif topic == self._topic_right:
                right_msgs.append(deserialize_message(data, right_msg_cls))

        return left_msgs, right_msgs

    def capture(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        if not self._initialized or not self._pairs:
            return None

        if self._index >= len(self._pairs):
            if self._loop:
                self._index = 0
            else:
                return None

        pair = self._pairs[self._index]
        self._index += 1
        return pair

    def release(self) -> None:
        self._initialized = False
        self._pairs = []
        self._index = 0

    def is_alive(self) -> bool:
        if not self._initialized:
            return False
        return self._loop or self._index < len(self._pairs)
