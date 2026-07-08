"""
Calibration loader for MP-01.

Loads stereo calibration files from disk and converts them into
StereoCalibration objects.

Responsibilities:
- Read calibration YAML files.
- Convert data into NumPy arrays.
- Validate required fields and matrix shapes.
- Cache loaded calibrations.

Does NOT:
- Compute calibration.
- Perform rectification.
- Use OpenCV.
- Perform perception.
"""

import logging
from pathlib import Path
from typing import Dict, Optional

import numpy as np
import yaml

from mp01_camera.calibration.stereo_calibration import StereoCalibration

logger = logging.getLogger(__name__)

# Expected shape for each matrix field. `None` in a position means "any
# length" (distortion vectors legitimately vary: 4, 5, 8, or 12 terms
# depending on the distortion model used during calibration).
_EXPECTED_SHAPES = {
    "intrinsic_left": (3, 3),
    "intrinsic_right": (3, 3),
    "rectification_left": (3, 3),
    "rectification_right": (3, 3),
    "projection_left": (3, 4),
    "projection_right": (3, 4),
    "rotation": (3, 3),
    "translation": (3,),
}

_REQUIRED_KEYS = (
    "camera_name",
    "image_width",
    "image_height",
    "intrinsic_left",
    "intrinsic_right",
    "distortion_left",
    "distortion_right",
    "rectification_left",
    "rectification_right",
    "projection_left",
    "projection_right",
    "rotation",
    "translation",
    "baseline",
)


class CalibrationLoader:
    """Loads and caches stereo calibration files."""

    def __init__(self):
        self._cache: Dict[str, StereoCalibration] = {}

    def load(self, calibration_file: str) -> Optional[StereoCalibration]:
        """
        Load a stereo calibration YAML file.

        Any failure — missing file, unreadable/malformed YAML, missing
        keys, or a matrix with the wrong shape — is logged and reported
        as `None` rather than raised. A hand-edited or corrupted
        calibration file is a routine field occurrence, not an
        exceptional program state, and callers (CameraManager) already
        treat `None` as "continue running this rig without
        camera_info" — that graceful-degradation path must be reachable
        for *every* way a calibration file can be bad, not just a
        missing one, or a single bad field silently takes the whole rig
        down instead of just its calibration.

        Parameters
        ----------
        calibration_file : str
            Path to calibration YAML.

        Returns
        -------
        StereoCalibration | None

        """
        if calibration_file in self._cache:
            return self._cache[calibration_file]

        path = Path(calibration_file)
        if not path.exists():
            logger.error(
                "Calibration file '%s' does not exist.", calibration_file
            )
            return None

        try:
            with open(path, "r") as file:
                data = yaml.safe_load(file)
        except (yaml.YAMLError, OSError) as exc:
            logger.error(
                "Calibration file '%s' could not be read/parsed: %s",
                calibration_file, exc,
            )
            return None

        if not isinstance(data, dict):
            logger.error(
                "Calibration file '%s' did not parse to a YAML mapping "
                "(got %s).", calibration_file, type(data).__name__,
            )
            return None

        missing = [key for key in _REQUIRED_KEYS if key not in data]
        if missing:
            logger.error(
                "Calibration file '%s' is missing required field(s): %s.",
                calibration_file, ", ".join(missing),
            )
            return None

        try:
            arrays = {
                key: np.asarray(data[key], dtype=np.float64)
                for key in _EXPECTED_SHAPES
            }
        except (TypeError, ValueError) as exc:
            logger.error(
                "Calibration file '%s' has a field that could not be "
                "converted to a numeric array: %s.", calibration_file, exc,
            )
            return None

        shape_errors = [
            f"{key} has shape {arrays[key].shape}, expected {expected}"
            for key, expected in _EXPECTED_SHAPES.items()
            if arrays[key].shape != expected
        ]
        if shape_errors:
            logger.error(
                "Calibration file '%s' has malformed matrix shape(s): %s.",
                calibration_file, "; ".join(shape_errors),
            )
            return None

        try:
            distortion_left = np.asarray(data["distortion_left"], dtype=np.float64).flatten()
            distortion_right = np.asarray(data["distortion_right"], dtype=np.float64).flatten()
            image_width = int(data["image_width"])
            image_height = int(data["image_height"])
            baseline = float(data["baseline"])
            camera_name = str(data["camera_name"])
        except (TypeError, ValueError) as exc:
            logger.error(
                "Calibration file '%s' has a scalar/vector field with an "
                "unexpected type: %s.", calibration_file, exc,
            )
            return None

        if image_width <= 0 or image_height <= 0:
            logger.error(
                "Calibration file '%s' has a non-positive image size "
                "(%dx%d).", calibration_file, image_width, image_height,
            )
            return None

        calibration = StereoCalibration(
            camera_name=camera_name,
            image_width=image_width,
            image_height=image_height,
            intrinsic_left=arrays["intrinsic_left"],
            intrinsic_right=arrays["intrinsic_right"],
            distortion_left=distortion_left,
            distortion_right=distortion_right,
            rectification_left=arrays["rectification_left"],
            rectification_right=arrays["rectification_right"],
            projection_left=arrays["projection_left"],
            projection_right=arrays["projection_right"],
            rotation=arrays["rotation"],
            translation=arrays["translation"],
            baseline=baseline,
        )

        self._cache[calibration_file] = calibration
        return calibration

    def get(self, calibration_file: str) -> Optional[StereoCalibration]:
        """Return a cached calibration if available."""
        return self._cache.get(calibration_file)

    def is_loaded(self, calibration_file: str) -> bool:
        """Check whether a calibration file has already been loaded."""
        return calibration_file in self._cache

    def clear_cache(self) -> None:
        """Remove all cached calibrations."""
        self._cache.clear()
