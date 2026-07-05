"""
Behavioral tests for CameraFactory's registration table.

Confirms the factory is genuinely open for extension: a new driver can
be registered without editing camera_factory.py, and unknown interfaces
produce a clear, actionable error listing what IS available.
"""

import pytest

from mp01_camera.camera_interfaces.camera_interface import CameraInterface
from mp01_camera.drivers.camera_factory import CameraFactory


class _FakeDriver(CameraInterface):
    def __init__(self, driver_config: dict):
        self.driver_config = driver_config

    def initialize(self) -> bool:
        return True

    def capture(self):
        return None

    def release(self) -> None:
        pass

    def is_alive(self) -> bool:
        return True


class TestBuiltInRegistrations:
    def test_default_interfaces_are_registered(self):
        for name in ("usb", "csi", "dataset", "rosbag"):
            assert CameraFactory.is_registered(name)

    def test_lookup_is_case_insensitive(self):
        assert CameraFactory.is_registered("USB")
        assert CameraFactory.is_registered("Usb")

    def test_unsupported_interface_raises_with_available_list(self):
        with pytest.raises(ValueError) as exc_info:
            CameraFactory.create_driver("not_a_real_interface", {})
        message = str(exc_info.value)
        assert "not_a_real_interface" in message
        assert "usb" in message  # confirms the error lists what IS valid


class TestExtensionWithoutEditingFactory:
    def test_register_new_interface_and_construct_it(self):
        CameraFactory.register("fake", lambda cfg: _FakeDriver(cfg))
        try:
            assert CameraFactory.is_registered("fake")
            driver = CameraFactory.create_driver("fake", {"answer": 42})
            assert isinstance(driver, _FakeDriver)
            assert driver.driver_config == {"answer": 42}
        finally:
            # Don't leak this test's registration into other tests.
            del CameraFactory._registry["fake"]

    def test_registering_same_name_twice_overwrites(self):
        CameraFactory.register("fake", lambda cfg: "first")
        CameraFactory.register("fake", lambda cfg: "second")
        try:
            assert CameraFactory.create_driver("fake", {}) == "second"
        finally:
            del CameraFactory._registry["fake"]
