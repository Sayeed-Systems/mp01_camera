"""
Behavioral tests for CameraManager.

Uses a fake CameraInterface driver (no real hardware / OpenCV device I/O)
injected by patching CameraFactory.create_driver, so these tests exercise
CameraManager's own orchestration logic in isolation.
"""

from unittest.mock import patch

import numpy as np

from mp01_camera.camera_manager import CameraManager
from mp01_camera.camera_interfaces.camera_interface import CameraInterface


class _FakeDriver(CameraInterface):
    """A CameraInterface double whose behavior is configured per-test."""

    def __init__(self, fail_initialize: bool = False, raise_on_construct: bool = False):
        if raise_on_construct:
            raise RuntimeError("simulated construction failure")
        self._fail_initialize = fail_initialize
        self._alive = False
        self.release_called = False
        self.drop_frames = False

    def initialize(self) -> bool:
        self._alive = not self._fail_initialize
        return self._alive

    def capture(self):
        if not self._alive or self.drop_frames:
            return None
        return np.zeros((10, 20, 3), dtype=np.uint8)

    def release(self) -> None:
        self._alive = False
        self.release_called = True

    def is_alive(self) -> bool:
        return self._alive


def _rig_config(enabled=True, interface="usb", **overrides):
    cfg = {
        "enabled": enabled,
        "interface": interface,
        "split_mode": "horizontal",
        "calibration_file": "",
    }
    cfg.update(overrides)
    return cfg


def _make_manager(stereo_rigs: dict) -> CameraManager:
    return CameraManager({"stereo_rigs": stereo_rigs})


class TestInitialize:
    def test_skips_disabled_rigs(self):
        manager = _make_manager({"front": _rig_config(enabled=False)})

        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ):
            result = manager.initialize()

        assert result is False
        assert manager.get_enabled_cameras() == []

    def test_all_rigs_disabled_returns_false(self):
        manager = _make_manager({})
        assert manager.initialize() is False

    def test_successful_rig_is_registered(self):
        manager = _make_manager({"front": _rig_config()})

        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ):
            result = manager.initialize()

        assert result is True
        assert manager.get_enabled_cameras() == ["front"]
        assert manager.get_camera("front") is not None

    def test_one_failing_rig_does_not_block_others(self):
        """
        Regression test for silent per-rig exception swallowing.

        A failure in one rig must not prevent a healthy rig from
        initializing, and initialize() must still report overall success
        when at least one rig comes up.
        """
        rigs = {
            "broken": _rig_config(),
            "front": _rig_config(),
        }
        manager = _make_manager(rigs)

        def factory(interface, driver_config):
            if driver_config is rigs["broken"]:
                raise ValueError("unsupported interface")
            return _FakeDriver()

        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            side_effect=factory,
        ):
            result = manager.initialize()

        assert result is True
        assert manager.get_enabled_cameras() == ["front"]

    def test_driver_that_fails_to_initialize_is_excluded(self):
        manager = _make_manager({"front": _rig_config()})

        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(fail_initialize=True),
        ):
            result = manager.initialize()

        assert result is False
        assert manager.get_enabled_cameras() == []


class TestReinitialize:
    def test_unknown_rig_returns_false(self):
        manager = _make_manager({"front": _rig_config()})
        assert manager.reinitialize("does_not_exist") is False

    def test_rebuilds_and_replaces_stale_camera(self):
        manager = _make_manager({"front": _rig_config()})

        first_driver = _FakeDriver()
        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=first_driver,
        ):
            manager.initialize()

        original_camera = manager.get_camera("front")

        second_driver = _FakeDriver()
        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=second_driver,
        ):
            result = manager.reinitialize("front")

        assert result is True
        assert first_driver.release_called is True
        assert manager.get_camera("front") is not original_camera

    def test_failed_reinitialize_leaves_rig_absent(self):
        manager = _make_manager({"front": _rig_config()})

        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(fail_initialize=True),
        ):
            result = manager.reinitialize("front")

        assert result is False
        assert manager.get_camera("front") is None


class TestShutdown:
    def test_releases_all_and_clears(self):
        manager = _make_manager({"front": _rig_config()})
        driver = _FakeDriver()

        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=driver,
        ):
            manager.initialize()

        manager.shutdown()

        assert driver.release_called is True
        assert manager.get_enabled_cameras() == []


class TestCaptureAll:
    def test_omits_dropped_frames(self):
        rigs = {
            "front": _rig_config(),
            "rear": _rig_config(),
        }
        manager = _make_manager(rigs)

        healthy = _FakeDriver()
        flaky = _FakeDriver()

        def factory(interface, driver_config):
            return healthy if driver_config is rigs["front"] else flaky

        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            side_effect=factory,
        ):
            manager.initialize()

        # 'rear' stays connected (is_alive() True) but drops this frame —
        # simulates a transient read failure, not a disconnect.
        flaky.drop_frames = True

        frames = manager.capture_all()
        assert "front" in frames
        assert "rear" not in frames


class TestCalibrationLoaderInjection:
    """
    Injected CalibrationLoader replaces the default one.

    CameraManager accepts an injected CalibrationLoader instead of always
    constructing its own — lets tests substitute a fake without patching
    the module-level import, and lets a real deployment share one loader
    (and its cache) across managers if ever needed.
    """

    def test_injected_loader_is_used_instead_of_a_default(self):
        calls = []

        class _FakeLoader:
            def load(self, path):
                calls.append(path)
                return None

        rigs = {"front": _rig_config(calibration_file="some_file.yaml")}
        manager = CameraManager({"stereo_rigs": rigs}, calibration_loader=_FakeLoader())

        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ):
            manager.initialize()

        assert calls == ["some_file.yaml"]

    def test_omitting_loader_still_works(self):
        """Default-construction path must keep working for existing callers."""
        manager = _make_manager({"front": _rig_config()})
        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ):
            assert manager.initialize() is True


class TestProductionSafetyWarnings:
    """
    Cover configuration that is bench-safe but unsafe to fly with.

    A rig with no calibration wired, or an unstable raw device_index,
    must say so loudly at build time — this was previously silent,
    discoverable only by noticing camera_info never showed up.

    Asserts against the module's `logger` object directly (rather than
    pytest's `caplog`) — `caplog` does not capture records in this
    environment's pytest/plugin combination (verified independently:
    even a trivial `logger.error(...)` inside `caplog.at_level(...)`
    produces an empty `caplog.records` here), so asserting on the
    logger call is the reliable option in this environment.
    """

    def test_missing_calibration_file_logs_error(self):
        manager = _make_manager({"front": _rig_config(calibration_file="")})
        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ), patch("mp01_camera.camera_manager.logger") as mock_logger:
            manager.initialize()

        messages = [call.args[0] for call in mock_logger.error.call_args_list]
        assert any("no calibration_file configured" in msg for msg in messages)

    def test_configured_calibration_file_does_not_trigger_the_warning(self):
        manager = _make_manager(
            {"front": _rig_config(calibration_file="some_file.yaml")}
        )
        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ), patch("mp01_camera.camera_manager.logger") as mock_logger:
            manager.initialize()

        messages = [call.args[0] for call in mock_logger.error.call_args_list]
        assert not any("no calibration_file configured" in msg for msg in messages)

    def test_usb_rig_without_device_name_match_logs_warning(self):
        manager = _make_manager(
            {"front": _rig_config(interface="usb", device_index=1)}
        )
        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ), patch("mp01_camera.camera_manager.logger") as mock_logger:
            manager.initialize()

        messages = [call.args[0] for call in mock_logger.warning.call_args_list]
        assert any("no device_name_match configured" in msg for msg in messages)

    def test_usb_rig_with_device_name_match_does_not_warn(self):
        manager = _make_manager(
            {"front": _rig_config(interface="usb", device_name_match="3D Global Shutter Camera")}
        )
        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ), patch("mp01_camera.camera_manager.logger") as mock_logger:
            manager.initialize()

        messages = [call.args[0] for call in mock_logger.warning.call_args_list]
        assert not any("no device_name_match configured" in msg for msg in messages)

    def test_non_usb_rig_is_not_warned_about_device_name_match(self):
        manager = _make_manager(
            {"front": _rig_config(interface="dataset", calibration_file="c.yaml")}
        )
        with patch(
            "mp01_camera.camera_manager.CameraFactory.create_driver",
            return_value=_FakeDriver(),
        ), patch("mp01_camera.camera_manager.logger") as mock_logger:
            manager.initialize()

        messages = [call.args[0] for call in mock_logger.warning.call_args_list]
        assert not any("device_name_match" in msg for msg in messages)
