"""
Behavioral tests for CameraStatus -> diagnostic_msgs conversion.

Before this module existed, a rig's health (fps, drops, uptime,
last_error, operational) was fully modeled in CameraStatus but never
reached anything outside a 10-second text log line. These tests pin
down the OK/WARN/ERROR classification that makes that data usable by
an external health monitor.
"""

from diagnostic_msgs.msg import DiagnosticStatus

from mp01_camera.models.camera_status import CameraStatus
from mp01_camera.ros_diagnostics import (
    build_diagnostic_array,
    camera_status_to_diagnostic_status,
)


def _status(**overrides) -> CameraStatus:
    defaults = dict(
        camera_name="front",
        interface="USBCamera",
        connected=True,
        initialized=True,
        streaming=True,
        healthy=True,
        frame_count=100,
        dropped_frames=0,
    )
    defaults.update(overrides)
    return CameraStatus(**defaults)


class TestErrorClassification:
    def test_not_operational_is_error(self):
        status = _status(connected=False)
        diag = camera_status_to_diagnostic_status("front", status)
        assert diag.level == DiagnosticStatus.ERROR

    def test_error_message_uses_last_error_when_present(self):
        status = _status(connected=False, last_error="driver failed to initialize")
        diag = camera_status_to_diagnostic_status("front", status)
        assert diag.message == "driver failed to initialize"


class TestWarnClassification:
    def test_low_success_rate_is_warn_even_if_operational(self):
        status = _status(frame_count=50, dropped_frames=50)  # 50% success
        diag = camera_status_to_diagnostic_status("front", status)
        assert diag.level == DiagnosticStatus.WARN

    def test_no_frames_yet_is_warn_not_error(self):
        status = _status(frame_count=0, dropped_frames=0)
        diag = camera_status_to_diagnostic_status("front", status)
        assert diag.level == DiagnosticStatus.WARN

    def test_unconfirmed_identity_is_warn_not_ok(self):
        """
        Verify an unconfirmed-identity fallback rig is WARN, not OK.

        A rig streaming valid frames from an unconfirmed-identity fallback
        device (device_name_match found no match — see usb_camera.py) must
        never classify as plain OK: that would give a downstream consumer
        or operator watching /diagnostics no way to detect that the camera
        behind this rig name may not be the physically intended one.
        """
        status = _status(identity_confirmed=False)
        diag = camera_status_to_diagnostic_status("front", status)
        assert diag.level == DiagnosticStatus.WARN
        assert "identity" in diag.message.lower()

    def test_unconfirmed_identity_does_not_override_error(self):
        """
        Verify ERROR is not downgraded to WARN by unconfirmed identity.

        An already-ERROR rig (not operational) must stay ERROR, not get
        downgraded to WARN just because identity is also unconfirmed.
        """
        status = _status(connected=False, identity_confirmed=False)
        diag = camera_status_to_diagnostic_status("front", status)
        assert diag.level == DiagnosticStatus.ERROR


class TestOkClassification:
    def test_healthy_high_success_rate_is_ok(self):
        status = _status(frame_count=1000, dropped_frames=1)
        diag = camera_status_to_diagnostic_status("front", status)
        assert diag.level == DiagnosticStatus.OK

    def test_confirmed_identity_is_ok(self):
        status = _status(frame_count=1000, dropped_frames=1, identity_confirmed=True)
        diag = camera_status_to_diagnostic_status("front", status)
        assert diag.level == DiagnosticStatus.OK


class TestFieldMapping:
    def test_hardware_id_and_name_include_rig_name(self):
        diag = camera_status_to_diagnostic_status("landing", _status())
        assert diag.hardware_id == "landing"
        assert "landing" in diag.name

    def test_values_carry_key_metrics(self):
        status = _status(frame_count=42, dropped_frames=1, fps=59.9)
        diag = camera_status_to_diagnostic_status("front", status)
        values = {kv.key: kv.value for kv in diag.values}

        assert values["frame_count"] == "42"
        assert values["dropped_frames"] == "1"
        assert values["fps"] == "59.90"
        assert values["interface"] == "USBCamera"
        assert values["identity_confirmed"] == "True"


class TestBuildDiagnosticArray:
    def test_one_entry_per_rig(self):
        statuses = {"front": _status(), "rear": _status(connected=False)}
        array = build_diagnostic_array(statuses)

        assert len(array.status) == 2
        names = {d.hardware_id for d in array.status}
        assert names == {"front", "rear"}

    def test_empty_statuses_produces_empty_array(self):
        array = build_diagnostic_array({})
        assert array.status == []
