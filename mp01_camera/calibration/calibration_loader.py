"""
Calibration loader for MP-01.

Loads stereo calibration files from disk and converts them into
StereoCalibration objects.

Responsibilities:
- Read calibration YAML files.
- Convert data into NumPy arrays.
- Validate required fields.
- Cache loaded calibrations.

Does NOT:
- Compute calibration.
- Perform rectification.
- Use OpenCV.
- Perform perception.
"""

from pathlib import Path
from typing import Dict, Optional

import numpy as np
import yaml

from mp01_camera.calibration.stereo_calibration import StereoCalibration


class CalibrationLoader:
    """
    Loads and caches stereo calibration files.
    """

    def __init__(self):
        self._cache: Dict[str, StereoCalibration] = {}

    def load(self, calibration_file: str) -> Optional[StereoCalibration]:
        """
        Load a stereo calibration YAML file.

        Parameters
        ----------
        calibration_file : str
            Path to calibration YAML.

        Returns
        -------
        StereoCalibration | None
        """

        path = Path(calibration_file)

        if not path.exists():
            return None

        # Return cached version if already loaded
        if calibration_file in self._cache:
            return self._cache[calibration_file]

        with open(path, "r") as file:
            data = yaml.safe_load(file)

        calibration = StereoCalibration(

            camera_name=data["camera_name"],

            image_width=data["image_width"],
            image_height=data["image_height"],

            intrinsic_left=np.asarray(
                data["intrinsic_left"],
                dtype=np.float64
            ),

            intrinsic_right=np.asarray(
                data["intrinsic_right"],
                dtype=np.float64
            ),

            distortion_left=np.asarray(
                data["distortion_left"],
                dtype=np.float64
            ),

            distortion_right=np.asarray(
                data["distortion_right"],
                dtype=np.float64
            ),

            rectification_left=np.asarray(
                data["rectification_left"],
                dtype=np.float64
            ),

            rectification_right=np.asarray(
                data["rectification_right"],
                dtype=np.float64
            ),

            projection_left=np.asarray(
                data["projection_left"],
                dtype=np.float64
            ),

            projection_right=np.asarray(
                data["projection_right"],
                dtype=np.float64
            ),

            rotation=np.asarray(
                data["rotation"],
                dtype=np.float64
            ),

            translation=np.asarray(
                data["translation"],
                dtype=np.float64
            ),

            baseline=float(data["baseline"])
        )

        self._cache[calibration_file] = calibration

        return calibration

    def get(self, calibration_file: str) -> Optional[StereoCalibration]:
        """
        Return a cached calibration if available.
        """
        return self._cache.get(calibration_file)

    def is_loaded(self, calibration_file: str) -> bool:
        """
        Check whether a calibration file has already been loaded.
        """
        return calibration_file in self._cache

    def clear_cache(self) -> None:
        """
        Remove all cached calibrations.
        """
        self._cache.clear()
