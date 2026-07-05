"""
Stereo calibration model for MP-01.

Pure immutable data container. Loaded by CalibrationLoader.
No computation. No OpenCV. No perception.
"""

from dataclasses import dataclass
import numpy as np


@dataclass(slots=True, frozen=True)
class StereoCalibration:
    """
    Immutable stereo calibration model for MP-01.
    """

    camera_name: str

    image_width: int
    image_height: int

    intrinsic_left: np.ndarray
    intrinsic_right: np.ndarray

    distortion_left: np.ndarray
    distortion_right: np.ndarray

    rectification_left: np.ndarray
    rectification_right: np.ndarray

    projection_left: np.ndarray
    projection_right: np.ndarray

    rotation: np.ndarray
    translation: np.ndarray

    baseline: float
