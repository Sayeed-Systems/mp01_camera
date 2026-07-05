"""
ROSBag camera driver for MP-01.

Replays stereo image topics from a ROS2 bag file.
Requires rosbag2_py and compatible bag format support.
Raises NotImplementedError until activated.

Expected bag topics
-------------------
topic_left  : sensor_msgs/Image
topic_right : sensor_msgs/Image
"""

from typing import Optional

import numpy as np

from mp01_camera.camera_interfaces.camera_interface import CameraInterface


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
    """

    def __init__(
        self,
        bag_path: str,
        topic_left: str,
        topic_right: str,
    ):
        self._bag_path = bag_path
        self._topic_left = topic_left
        self._topic_right = topic_right
        self._initialized: bool = False

    def initialize(self) -> bool:
        raise NotImplementedError(
            "ROSBagCamera requires rosbag2_py integration. "
            "This driver is not yet activated."
        )

    def capture(self) -> Optional[np.ndarray]:
        raise NotImplementedError("ROSBagCamera is not initialized.")

    def release(self) -> None:
        self._initialized = False

    def is_alive(self) -> bool:
        return self._initialized
