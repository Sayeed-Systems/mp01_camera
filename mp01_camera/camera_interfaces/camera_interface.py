"""
Abstract camera interface for MP-01.

Every camera driver must implement this interface.
"""

from abc import ABC, abstractmethod
from typing import Optional
import numpy as np


class CameraInterface(ABC):
    """
    Base interface for all camera drivers.
    """

    @abstractmethod
    def initialize(self) -> bool:
        """
        Initialize the camera.

        Returns:
            True if initialization succeeds.
        """
        pass

    @abstractmethod
    def capture(self) -> Optional[np.ndarray]:
        """
        Capture a frame.

        Returns:
            NumPy image or None if capture fails.
        """
        pass

    @abstractmethod
    def release(self) -> None:
        """
        Release camera resources.
        """
        pass

    @abstractmethod
    def is_alive(self) -> bool:
        """
        Returns:
            True if the camera is operational.
        """
        pass
