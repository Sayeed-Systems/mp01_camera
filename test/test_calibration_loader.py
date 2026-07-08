"""
Behavioral tests for CalibrationLoader.

A calibration file is field-edited by humans after a calibration
procedure — it must degrade the same way (return None, log, keep the
rig running without camera_info) whether it's missing, unparsable,
missing a field, or has a matrix with the wrong shape. Silently raising
out of `load()` would take the whole rig down via CameraManager's
blanket exception handler instead of just disabling camera_info, which
is the actual regression this file guards against.
"""

import textwrap

import numpy as np
import pytest

from mp01_camera.calibration.calibration_loader import CalibrationLoader

_VALID_YAML = textwrap.dedent(
    """
    camera_name: front
    image_width: 640
    image_height: 480
    intrinsic_left: [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]]
    intrinsic_right: [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]]
    distortion_left: [0.0, 0.0, 0.0, 0.0, 0.0]
    distortion_right: [0.0, 0.0, 0.0, 0.0, 0.0]
    rectification_left: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    rectification_right: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    projection_left: [[500.0, 0.0, 320.0, 0.0], [0.0, 500.0, 240.0, 0.0], [0.0, 0.0, 1.0, 0.0]]
    projection_right: [[500.0, 0.0, 320.0, -30.0], [0.0, 500.0, 240.0, 0.0], [0.0, 0.0, 1.0, 0.0]]
    rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    translation: [0.06, 0.0, 0.0]
    baseline: 0.06
    """
)


def _write(tmp_path, contents, name="calib.yaml"):
    path = tmp_path / name
    path.write_text(contents)
    return str(path)


class TestMissingFile:
    def test_nonexistent_path_returns_none(self, tmp_path):
        loader = CalibrationLoader()
        assert loader.load(str(tmp_path / "does_not_exist.yaml")) is None


class TestMalformedYaml:
    def test_unparsable_yaml_returns_none_not_raises(self, tmp_path):
        path = _write(tmp_path, "camera_name: [unterminated")
        loader = CalibrationLoader()
        assert loader.load(path) is None

    def test_non_mapping_yaml_returns_none(self, tmp_path):
        path = _write(tmp_path, "- just\n- a\n- list\n")
        loader = CalibrationLoader()
        assert loader.load(path) is None

    def test_empty_file_returns_none(self, tmp_path):
        path = _write(tmp_path, "")
        loader = CalibrationLoader()
        assert loader.load(path) is None


class TestMissingFields:
    def test_missing_required_key_returns_none_not_raises(self, tmp_path):
        """
        Regression test for a missing key raising instead of returning None.

        Previously a missing key raised an uncaught KeyError here,
        which propagated through CameraManager's exception handler and
        failed the *entire* rig instead of just disabling camera_info
        for it.
        """
        broken = _VALID_YAML.replace("baseline: 0.06\n", "")
        path = _write(tmp_path, broken)
        loader = CalibrationLoader()
        assert loader.load(path) is None


class TestMalformedShapes:
    def test_wrong_shape_intrinsic_matrix_returns_none(self, tmp_path):
        broken = _VALID_YAML.replace(
            "intrinsic_left: [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]]",
            "intrinsic_left: [[500.0, 0.0], [0.0, 500.0]]",
        )
        path = _write(tmp_path, broken)
        loader = CalibrationLoader()
        assert loader.load(path) is None

    def test_wrong_shape_projection_matrix_returns_none(self, tmp_path):
        original_projection_left = (
            "projection_left: [[500.0, 0.0, 320.0, 0.0], "
            "[0.0, 500.0, 240.0, 0.0], [0.0, 0.0, 1.0, 0.0]]"
        )
        broken = _VALID_YAML.replace(
            original_projection_left,
            "projection_left: [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0]]",
        )
        path = _write(tmp_path, broken)
        loader = CalibrationLoader()
        assert loader.load(path) is None

    def test_non_numeric_field_returns_none(self, tmp_path):
        broken = _VALID_YAML.replace(
            "baseline: 0.06", "baseline: \"not-a-number\""
        )
        path = _write(tmp_path, broken)
        loader = CalibrationLoader()
        assert loader.load(path) is None

    def test_non_positive_image_size_returns_none(self, tmp_path):
        broken = _VALID_YAML.replace("image_width: 640", "image_width: 0")
        path = _write(tmp_path, broken)
        loader = CalibrationLoader()
        assert loader.load(path) is None


class TestValidCalibration:
    def test_loads_and_converts_all_fields(self, tmp_path):
        path = _write(tmp_path, _VALID_YAML)
        loader = CalibrationLoader()

        calibration = loader.load(path)

        assert calibration is not None
        assert calibration.camera_name == "front"
        assert calibration.image_width == 640
        assert calibration.image_height == 480
        assert calibration.intrinsic_left.shape == (3, 3)
        assert calibration.projection_right.shape == (3, 4)
        assert calibration.translation.shape == (3,)
        assert calibration.baseline == pytest.approx(0.06)
        assert isinstance(calibration.intrinsic_left, np.ndarray)

    def test_second_load_returns_cached_instance(self, tmp_path):
        path = _write(tmp_path, _VALID_YAML)
        loader = CalibrationLoader()

        first = loader.load(path)
        second = loader.load(path)

        assert first is second
        assert loader.is_loaded(path) is True

    def test_get_returns_none_before_load(self, tmp_path):
        path = _write(tmp_path, _VALID_YAML)
        loader = CalibrationLoader()
        assert loader.get(path) is None

    def test_clear_cache_forces_reload(self, tmp_path):
        path = _write(tmp_path, _VALID_YAML)
        loader = CalibrationLoader()

        first = loader.load(path)
        loader.clear_cache()
        assert loader.is_loaded(path) is False

        second = loader.load(path)
        assert first is not second
        assert first.camera_name == second.camera_name
