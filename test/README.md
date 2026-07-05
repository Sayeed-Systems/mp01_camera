# test/

63 tests, all hardware-free — every `cv2.VideoCapture` call and every
driver is mocked, so the full suite runs without a camera attached and
without ROS running.

| File | Covers |
|---|---|
| `test_camera_manager.py` | Rig lifecycle, per-rig failure isolation, `reinitialize()`, injected `CalibrationLoader`, thread-safe `_cameras` registry |
| `test_stereo_camera.py` | Split-mode normalization, drop accounting, status-snapshot safety (`get_status()` returns a copy, not a live reference), malformed-frame handling |
| `test_usb_camera.py` | Open/capture/release against a mocked `cv2.VideoCapture`, the busy-device retry logic, and `device_name_match` resolution via `/sys/class/video4linux/` |
| `test_image_publisher.py` | numpy → `sensor_msgs/Image` conversion correctness, including the `array.array` fast-path regression guard (see [`BENCHMARKS.md`](../BENCHMARKS.md)) |
| `test_camera_factory.py` | The driver registration table — registering, overriding, and the error message for an unknown interface |
| `test_flake8.py`, `test_pep257.py`, `test_copyright.py` | Standard `ament` lint/style checks |

## Running them

```bash
source /opt/ros/humble/setup.bash
cd /root/mp01_ws/src/mp01_camera
export PYTHONPATH=/root/mp01_ws/src/mp01_camera:$PYTHONPATH
python3 -m pytest test/ -v
```

Or via colcon: `colcon test --packages-select mp01_camera`.

Current status: 61 passing, 1 skipped (`ament_copyright` — no header
convention configured yet), 1 pre-existing `ament_pep257` failure in
legacy files predating this test suite. See
[`BENCHMARKS.md`](../BENCHMARKS.md) for exact reproduction output.
