"""
Canonical stereo frame model for MP-01.

Represents one synchronized stereo capture regardless of the
underlying camera hardware or interface.
"""

from dataclasses import dataclass, field
from typing import Optional

import numpy as np
import time


@dataclass(slots=True)
class StereoFrame:
    """
    Standard stereo frame exchanged throughout the MP-01 system.
    """

    # Camera Information
    camera_name: str

    # Image Data
    left_image: np.ndarray
    right_image: np.ndarray

    # Timing
    timestamp: float = field(default_factory=time.time)

    # Frame Information
    frame_id: int = 0

    # Optional Metadata
    width: Optional[int] = None
    height: Optional[int] = None

    def __post_init__(self):
        if self.left_image is not None and self.width is None:
            self.width = self.left_image.shape[1]

        if self.left_image is not None and self.height is None:
            self.height = self.left_image.shape[0]

    @property
    def resolution(self):
        """
        Returns:
            (width, height)
        """
        return self.width, self.height

    @property
    def shape(self):
        """
        Returns:
            Image shape.
        """
        return self.left_image.shape

    @property
    def is_valid(self):
        """
        Basic validation of the stereo frame.
        """

        if self.left_image is None:
            return False

        if self.right_image is None:
            return False

        if self.left_image.shape != self.right_image.shape:
            return False

        return True
