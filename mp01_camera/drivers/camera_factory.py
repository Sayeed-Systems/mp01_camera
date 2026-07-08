"""
Camera driver factory for MP-01.

Creates the correct CameraInterface implementation for a given interface
type. Each driver extracts its own required parameters from driver_config.
No stereo logic. No ROS. No calibration.

Uses a registration table rather than an if/elif chain so a new driver
can be added by calling `CameraFactory.register(...)` — typically once,
at import time in the new driver's own module — instead of editing this
file. This keeps the factory open for extension / closed for
modification, which matters once CSI/Jetson or CUDA-backed drivers
become real (today they are NotImplementedError stubs).
"""

from typing import Callable, Dict

from mp01_camera.camera_interfaces.camera_interface import CameraInterface
from mp01_camera.drivers.usb_camera import USBCamera
from mp01_camera.drivers.csi_camera import CSICamera
from mp01_camera.drivers.dataset_camera import DatasetCamera
from mp01_camera.drivers.rosbag_camera import ROSBagCamera

_Builder = Callable[[dict], CameraInterface]


def _build_usb(driver_config: dict) -> CameraInterface:
    return USBCamera(
        device_index=driver_config.get("device_index", 0),
        width=driver_config.get("width", 1280),
        height=driver_config.get("height", 480),
        fps=driver_config.get("fps", 30),
        open_retry_attempts=driver_config.get("open_retry_attempts", 3),
        open_retry_delay_s=driver_config.get("open_retry_delay_s", 0.5),
        device_name_match=driver_config.get("device_name_match", ""),
    )


def _build_csi(driver_config: dict) -> CameraInterface:
    return CSICamera(
        sensor_id=driver_config.get("sensor_id", 0),
        width=driver_config.get("width", 1280),
        height=driver_config.get("height", 480),
        fps=driver_config.get("fps", 30),
        flip_method=driver_config.get("flip_method", 0),
    )


def _build_dataset(driver_config: dict) -> CameraInterface:
    return DatasetCamera(
        dataset_path=driver_config["dataset_path"],
        loop=driver_config.get("loop", True),
    )


def _build_rosbag(driver_config: dict) -> CameraInterface:
    return ROSBagCamera(
        bag_path=driver_config["bag_path"],
        topic_left=driver_config.get("topic_left", "/camera/left/image_raw"),
        topic_right=driver_config.get("topic_right", "/camera/right/image_raw"),
        loop=driver_config.get("loop", True),
    )


class CameraFactory:
    """
    Factory for constructing camera driver instances.

    Uses a registration table keyed by interface name.
    """

    _registry: Dict[str, _Builder] = {}

    @classmethod
    def register(cls, interface: str, builder: _Builder) -> None:
        """
        Register a builder function for an interface name.

        Parameters
        ----------
        interface : str
            Interface identifier as it appears in `camera.yaml`
            (case-insensitive).
        builder : Callable[[dict], CameraInterface]
            Takes the rig's `driver_config` dict and returns a
            constructed (but not yet initialized) driver instance.

        """
        cls._registry[interface.lower()] = builder

    @classmethod
    def is_registered(cls, interface: str) -> bool:
        return interface.lower() in cls._registry

    @classmethod
    def registered_interfaces(cls) -> list:
        return sorted(cls._registry.keys())

    @staticmethod
    def create_driver(
        interface: str,
        driver_config: dict,
    ) -> CameraInterface:
        """
        Create a camera driver from a configuration dictionary.

        Parameters
        ----------
        interface : str
            Driver type identifier: "usb", "csi", "dataset", "rosbag".
        driver_config : dict
            Driver-specific configuration. Each driver extracts only
            the keys it requires.

        Returns
        -------
        CameraInterface

        Raises
        ------
        ValueError
            If the interface type is not registered.
        KeyError
            If a required key is missing from driver_config.

        """
        key = interface.lower()
        builder = CameraFactory._registry.get(key)

        if builder is None:
            available = ", ".join(CameraFactory.registered_interfaces()) or "none"
            raise ValueError(
                f"Unsupported camera interface: '{interface}'. "
                f"Registered interfaces: {available}."
            )

        return builder(driver_config)


CameraFactory.register("usb", _build_usb)
CameraFactory.register("csi", _build_csi)
CameraFactory.register("dataset", _build_dataset)
CameraFactory.register("rosbag", _build_rosbag)
