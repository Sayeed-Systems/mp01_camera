"""
ROS2 image publisher for MP-01.

Converts StereoFrame objects into sensor_msgs/Image and
sensor_msgs/CameraInfo messages and publishes them.

Responsibilities
----------------
- Publish left/right image_raw topics.
- Publish left/right camera_info topics when calibration is available.
- Convert numpy arrays to sensor_msgs/Image.
- Encode StereoCalibration into sensor_msgs/CameraInfo.

Does NOT
---------
- Capture images.
- Know about camera hardware.
- Perform rectification, disparity, or depth estimation.
"""

import array
from typing import Optional

import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from mp01_camera.calibration.stereo_calibration import StereoCalibration
from mp01_camera.models.stereo_frame import StereoFrame


class ImagePublisher:
    """
    Publishes stereo images for one camera rig.

    Constructor parameters
    ----------------------
    node : Node
        The owning ROS2 node (used to create publishers and read the clock).
    camera_name : str
        Logical name of this stereo rig (used for logging).
    topic_namespace : str
        Base namespace for published topics, e.g. "/camera/front".
        Produces:
            {namespace}/left/image_raw
            {namespace}/right/image_raw
            {namespace}/left/camera_info   (when calibration is available)
            {namespace}/right/camera_info  (when calibration is available)
    frame_id_left : str
        TF frame ID for the left optical frame.
    frame_id_right : str
        TF frame ID for the right optical frame.
    """

    _QOS_DEPTH = 10

    def __init__(
        self,
        node: Node,
        camera_name: str,
        topic_namespace: str,
        frame_id_left: str,
        frame_id_right: str,
    ):
        self._node = node
        self._camera_name = camera_name
        self._frame_id_left = frame_id_left
        self._frame_id_right = frame_id_right

        ns = topic_namespace.rstrip("/")

        self._pub_left = node.create_publisher(
            Image, f"{ns}/left/image_raw", self._QOS_DEPTH
        )
        self._pub_right = node.create_publisher(
            Image, f"{ns}/right/image_raw", self._QOS_DEPTH
        )
        self._pub_info_left = node.create_publisher(
            CameraInfo, f"{ns}/left/camera_info", self._QOS_DEPTH
        )
        self._pub_info_right = node.create_publisher(
            CameraInfo, f"{ns}/right/camera_info", self._QOS_DEPTH
        )

    def publish(
        self,
        frame: StereoFrame,
        calibration: Optional[StereoCalibration] = None,
    ) -> None:
        """
        Publish left and right images, and CameraInfo if calibration is set.

        Parameters
        ----------
        frame : StereoFrame
            Stereo frame to publish.
        calibration : StereoCalibration | None
            Calibration data for CameraInfo. Omitted if None.
        """

        stamp = self._node.get_clock().now().to_msg()

        self._pub_left.publish(
            self._to_image_msg(frame.left_image, self._frame_id_left, stamp)
        )
        self._pub_right.publish(
            self._to_image_msg(frame.right_image, self._frame_id_right, stamp)
        )

        if calibration is not None:
            self._pub_info_left.publish(
                self._to_camera_info_msg(calibration, "left", stamp)
            )
            self._pub_info_right.publish(
                self._to_camera_info_msg(calibration, "right", stamp)
            )

    # ------------------------------------------------------------------
    # Message conversion
    # ------------------------------------------------------------------

    def _to_image_msg(
        self,
        image: np.ndarray,
        frame_id: str,
        stamp,
    ) -> Image:
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height = image.shape[0]
        msg.width = image.shape[1]

        if image.ndim == 2:
            msg.encoding = "mono8"
            msg.step = image.shape[1]
        elif image.shape[2] == 4:
            msg.encoding = "bgra8"
            msg.step = image.shape[1] * 4
        else:
            msg.encoding = "bgr8"
            msg.step = image.shape[1] * 3

        msg.is_bigendian = False
        # rclpy's generated setter for `uint8[]` fields validates every
        # element in pure Python unless the value is already an
        # array.array('B', ...) — assigning raw bytes here previously cost
        # ~70ms per message (vs ~0.3ms), an 8-9x throughput penalty on the
        # whole capture->publish loop. Measured live: this single change
        # took the pipeline from ~6.5 fps to real-time.
        msg.data = array.array("B", image.tobytes())
        return msg

    def _to_camera_info_msg(
        self,
        calibration: StereoCalibration,
        side: str,
        stamp,
    ) -> CameraInfo:
        is_left = side == "left"

        msg = CameraInfo()
        msg.header.stamp = stamp
        msg.header.frame_id = (
            self._frame_id_left if is_left else self._frame_id_right
        )
        msg.width = calibration.image_width
        msg.height = calibration.image_height
        msg.distortion_model = "plumb_bob"

        K = calibration.intrinsic_left if is_left else calibration.intrinsic_right
        D = calibration.distortion_left if is_left else calibration.distortion_right
        R = calibration.rectification_left if is_left else calibration.rectification_right
        P = calibration.projection_left if is_left else calibration.projection_right

        msg.k = K.flatten().tolist()
        msg.d = D.flatten().tolist()
        msg.r = R.flatten().tolist()
        msg.p = P.flatten().tolist()

        return msg
