"""
Camera type definitions for MP-01.
"""

from enum import Enum


class CameraRole(Enum):
    FRONT = "front"
    LANDING = "landing"
    REAR = "rear"


class SplitMode(Enum):
    HORIZONTAL = "horizontal"
    VERTICAL = "vertical"
