"""
Dataset camera driver for MP-01.

Reads stereo frames from a directory of image files on disk.
Suitable for offline development and regression testing without hardware.

Expected directory layouts
--------------------------
Separate left/right pairs:
    left_000.png, left_001.png, ...
    right_000.png, right_001.png, ...
    capture() returns (left_ndarray, right_ndarray)

Single side-by-side stereo images:
    stereo_000.png, stereo_001.png, ...  OR  *.png
    capture() returns a single ndarray (split by StereoCamera._normalize)
"""

from pathlib import Path
from typing import List, Optional, Tuple, Union

import cv2
import numpy as np

from mp01_camera.camera_interfaces.camera_interface import CameraInterface


class DatasetCamera(CameraInterface):
    """
    Reads pre-captured stereo image pairs from a dataset directory.

    Constructor parameters
    ----------------------
    dataset_path : str
        Root directory containing the image files.
    loop : bool
        Restart from the first frame when the dataset is exhausted.
    """

    def __init__(
        self,
        dataset_path: str,
        loop: bool = True,
    ):
        self._dataset_path = Path(dataset_path)
        self._loop = loop
        self._frames: List[Tuple[Path, Optional[Path]]] = []
        self._index: int = 0
        self._initialized: bool = False

    def initialize(self) -> bool:
        if not self._dataset_path.exists():
            return False

        left_files = sorted(self._dataset_path.glob("left_*.png"))
        right_files = sorted(self._dataset_path.glob("right_*.png"))

        if left_files and len(left_files) == len(right_files):
            self._frames = list(zip(left_files, right_files))
        else:
            stereo_files = sorted(self._dataset_path.glob("stereo_*.png"))
            if not stereo_files:
                stereo_files = sorted(self._dataset_path.glob("*.png"))
            self._frames = [(p, None) for p in stereo_files]

        if not self._frames:
            return False

        self._index = 0
        self._initialized = True
        return True

    def capture(self) -> Optional[Union[np.ndarray, Tuple[np.ndarray, np.ndarray]]]:
        if not self._initialized or not self._frames:
            return None

        if self._index >= len(self._frames):
            if self._loop:
                self._index = 0
            else:
                return None

        left_path, right_path = self._frames[self._index]
        self._index += 1

        if right_path is not None:
            left = cv2.imread(str(left_path))
            right = cv2.imread(str(right_path))
            if left is None or right is None:
                return None
            return (left, right)

        frame = cv2.imread(str(left_path))
        return frame

    def release(self) -> None:
        self._initialized = False
        self._frames = []
        self._index = 0

    def is_alive(self) -> bool:
        if not self._initialized:
            return False
        return self._loop or self._index < len(self._frames)
