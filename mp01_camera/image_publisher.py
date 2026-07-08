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
- Stamp every message with the time the frame was actually captured,
  not the time it happened to be published.

Does NOT
---------
- Capture images.
- Know about camera hardware.
- Perform rectification, disparity, or depth estimation.
"""

import array
from typing import Optional

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, Image

from mp01_camera.calibration.stereo_calibration import StereoCalibration
from mp01_camera.models.stereo_frame import StereoFrame

_RELIABILITY_POLICIES = {
    "best_effort": ReliabilityPolicy.BEST_EFFORT,
    "reliable": ReliabilityPolicy.RELIABLE,
}


class ImagePublisher:
    """
    Publishes stereo images for one camera rig.

    Constructor parameters
    ----------------------
    node : Node
        The owning ROS2 node (used to create publishers).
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
    qos_reliability : str
        "best_effort" (default) or "reliable". Real-time sensor image
        streams default to best-effort so a slow or absent subscriber
        can never backpressure the capture thread — this mirrors the
        convention used by image_transport / SensorDataQoS throughout
        the ROS2 ecosystem. Set to "reliable" only for links where
        every frame must arrive (e.g. a bench recorder) and where the
        subscriber is known to keep up.
    depth : int
        QoS history depth (default 10).
    """

    def __init__(
        self,
        node: Node,
        camera_name: str,
        topic_namespace: str,
        frame_id_left: str,
        frame_id_right: str,
        qos_reliability: str = "best_effort",
        depth: int = 10,
    ):
        self._node = node
        self._camera_name = camera_name
        self._frame_id_left = frame_id_left
        self._frame_id_right = frame_id_right

        ns = topic_namespace.rstrip("/")

        reliability = _RELIABILITY_POLICIES.get(qos_reliability.lower())
        if reliability is None:
            node.get_logger().warning(
                f"[{camera_name}] unknown qos_reliability "
                f"'{qos_reliability}' — defaulting to best_effort."
            )
            reliability = ReliabilityPolicy.BEST_EFFORT

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=depth,
            reliability=reliability,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._pub_left = node.create_publisher(Image, f"{ns}/left/image_raw", qos)
        self._pub_right = node.create_publisher(Image, f"{ns}/right/image_raw", qos)
        self._pub_info_left = node.create_publisher(
            CameraInfo, f"{ns}/left/camera_info", qos
        )
        self._pub_info_right = node.create_publisher(
            CameraInfo, f"{ns}/right/camera_info", qos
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
            Stereo frame to publish. `frame.timestamp` (the wall-clock
            time captured immediately after the driver returned the
            frame — see `StereoCamera.capture()`) is used as the
            message header stamp. Using the node clock at publish time
            instead would bias every downstream consumer's notion of
            "when this frame was taken" by however long capture,
            normalization, and queuing took, which corrupts time
            alignment for anything fusing this with other sensors
            (VIO, EKF).
        calibration : StereoCalibration | None
            Calibration data for CameraInfo. Omitted if None.

        """
        stamp = self._stamp_from_epoch(frame.timestamp)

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

    @staticmethod
    def _stamp_from_epoch(epoch_seconds: float) -> TimeMsg:
        """Convert a `time.time()`-style float into a builtin_interfaces/Time."""
        sec = int(epoch_seconds)
        nanosec = int(round((epoch_seconds - sec) * 1_000_000_000))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        msg = TimeMsg()
        msg.sec = sec
        msg.nanosec = nanosec
        return msg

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

        if image.ndim == 2 or (image.ndim == 3 and image.shape[2] == 1):
            msg.encoding = "mono8"
            msg.step = image.shape[1]
        elif image.ndim == 3 and image.shape[2] == 3:
            msg.encoding = "bgr8"
            msg.step = image.shape[1] * 3
        elif image.ndim == 3 and image.shape[2] == 4:
            msg.encoding = "bgra8"
            msg.step = image.shape[1] * 4
        else:
            raise ValueError(
                f"Cannot encode image with shape {image.shape} — expected "
                "2D mono, or 3D with 1, 3, or 4 channels."
            )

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
