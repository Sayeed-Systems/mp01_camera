# mp01_camera

[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![License: MIT](https://img.shields.io/badge/license-MIT-4ade80.svg)](LICENSE)
[![Tests](https://img.shields.io/badge/tests-61%20passing-4ade80)](test/)
[![Python](https://img.shields.io/badge/python-3.10-e8a33d?logo=python&logoColor=white)](package.xml)

Stereo camera acquisition layer for MP-01, an autonomous indoor UAV
platform. Turns a physical USB stereo rig into ROS 2 topics — nothing
more. Rectification, disparity, depth, and navigation decisions all
live in downstream packages (`mp01_perception` and beyond); this
package's only job is to get clean, correctly-split,
correctly-timestamped stereo frames onto the ROS graph as reliably as
a production robotics platform requires.

![Live stereo feed captured from the running stream_server_node](docs/assets/mp01_camera_stream.gif)

*Real output — captured live from `stream_server_node` against the
connected hardware (3D Global Shutter Camera, USB/V4L2), not a
simulation. See [`BENCHMARKS.md`](BENCHMARKS.md) for the numbers
behind it, including the fix that took this pipeline from 6.5 fps to
a sustained 60 fps.*

## Quick start

```bash
source /opt/ros/humble/setup.bash
source /root/mp01_ws/install/setup.bash

# Camera + a browser-viewable live stream (the common case, works headless)
ros2 launch mp01_camera full_system.launch.py
# → open http://localhost:8080/
```

That's the one command you need day-to-day. Everything else below is
reference material for when you actually need to change something.

### Other launch variants

```bash
# Also pop a native cv2 window (needs a real $DISPLAY)
ros2 launch mp01_camera full_system.launch.py enable_viewer:=true

# Camera only, no display of any kind
ros2 launch mp01_camera full_system.launch.py enable_stream:=false

# A different rig / a different stream port
ros2 launch mp01_camera full_system.launch.py rig:=landing stream_port:=8081
```

## Architecture

![Layered architecture — ROS layer, orchestration, domain, and driver layers](docs/assets/architecture_layers.png)

Strict layering, enforced by convention: the ROS layer (`camera_node`,
`camera_viewer_node`, `stream_server_node`) is the only place that
imports `rclpy`. Everything below it — orchestration, domain logic,
drivers — is plain, hardware-agnostic Python, independently testable
without ROS or a camera attached (see the 61 tests in `test/`).

![ROS computation graph — topics, subscribers, and external interfaces](docs/assets/node_graph.png)

`CameraViewerNode` and `StreamServerNode` are independent nodes that
only *subscribe* to `CameraNode`'s topics — neither imports the other's
code, and neither touches hardware.

## Nodes

| Node | Executable | What it does | Key params |
|---|---|---|---|
| Acquisition | `camera_node` | Opens hardware, publishes topics | `config_file` |
| Native viewer | `camera_viewer_node` | Side-by-side `cv2.imshow` window (needs `$DISPLAY`; logs headless and keeps running if there isn't one) | `topic_namespace`, `display_rate_hz`, `sync_slop_s` |
| Stream server | `stream_server_node` | MJPEG over plain HTTP, viewable in any browser, no ROS tooling needed on the viewing side | `topic_namespace`, `port` (8080), `target_fps` (30), `jpeg_quality` (80) |

Topics published per enabled rig (e.g. `front`):
```
/camera/front/left/image_raw    sensor_msgs/Image
/camera/front/right/image_raw   sensor_msgs/Image
/camera/front/left/camera_info  sensor_msgs/CameraInfo   (only if calibration_file is set)
/camera/front/right/camera_info sensor_msgs/CameraInfo
```

## Configuring a rig (`config/camera.yaml`)

```yaml
camera_node:
  ros__parameters:
    stereo_rigs:
      front:
        enabled: true
        interface: "usb"                 # usb | csi | dataset | rosbag
        device_index: 0                  # fallback — see device_name_match
        device_name_match: "3D Global Shutter Camera"
        width: 1280
        height: 480
        fps: 60
        split_mode: "horizontal"         # or "vertical"
        frame_id_left: "front_left_camera"
        frame_id_right: "front_right_camera"
        topic_namespace: "/camera/front"
        calibration_file: ""             # path to a StereoCalibration YAML, optional
        open_retry_attempts: 3           # optional, defaults shown
        open_retry_delay_s: 0.5
```

**`device_name_match`** (recommended — already set for the front rig):
matches the camera by its kernel-reported name
(`/sys/class/video4linux/videoN/name`) instead of trusting a raw index.
USB enumeration order isn't guaranteed stable — another camera plugged
in first, or a hub renumbering after reboot, can silently shift
`device_index` to point at the wrong physical camera. Setting this once
means you never have to notice or fix that. Leave it empty to disable
and use `device_index` as a plain fixed index (backward compatible).

To see what a connected camera reports:
```bash
cat /sys/class/video4linux/video0/name
```

## Troubleshooting

**"device did not open (already in use...)" right after a previous run.**
The driver already retries transient busy states automatically (see
`open_retry_attempts` above) — if you still see this after 3 attempts,
something is genuinely still holding the device. Almost always this
means a previous process was **suspended with Ctrl-Z instead of
terminated with Ctrl-C** — Ctrl-Z leaves it alive (just paused), still
holding the camera, and it never runs the cleanup code that releases
it. Check:
```bash
jobs                              # shows "Stopped" if you Ctrl-Z'd something
ps aux | grep camera_node         # or check for it directly
kill -9 <pid>                     # or: fg, then Ctrl-C properly
```

**Stream server won't start on the expected port.** It automatically
tries the next 4 ports if the requested one is taken (logs a warning
with the port it actually bound) — if it still fails, check
`ps aux | grep stream_server_node` for a leftover instance.

**Node starts but logs "No stereo rigs could be initialized."** Check
`camera.yaml` — either no rig has `enabled: true`, or every enabled rig
failed for a logged reason (bad `interface` name, hardware not present,
config file malformed). The log always states *why* — this was fixed
in an audit pass; it used to fail silently.

**Live stream shows a red "STALE" banner.** `camera_node` has stopped
publishing (crashed, disconnected, or was never started) — the stream
server flags this rather than silently freezing on the last frame. Check
`camera_node`'s own log/diagnostics.

## Testing

```bash
source /opt/ros/humble/setup.bash
cd /root/mp01_ws/src/mp01_camera
export PYTHONPATH=/root/mp01_ws/src/mp01_camera:$PYTHONPATH
python3 -m pytest test/ -v          # all hardware-free, mocked cv2/drivers
```

Or via colcon: `colcon test --packages-select mp01_camera`.

See [`BENCHMARKS.md`](BENCHMARKS.md) for reproducible, real-hardware
performance numbers — including a standalone benchmark script that
doesn't require trusting anything on faith.

## Adding a new driver

Drivers register themselves with `CameraFactory` — no existing file
needs editing:

```python
# in your new driver's module
from mp01_camera.drivers.camera_factory import CameraFactory

class MyCamera(CameraInterface):
    ...

CameraFactory.register("my_interface", lambda cfg: MyCamera(
    some_param=cfg.get("some_param", "default"),
))
```

Then reference `interface: "my_interface"` in `camera.yaml`. Must
implement `CameraInterface`'s four methods (`initialize`, `capture`,
`release`, `is_alive`).

## What's deliberately NOT implemented

`CSICamera` (Jetson/GStreamer) and `ROSBagCamera` are honest
`NotImplementedError` stubs — real placeholders for real future work,
not bugs. Hardware-level multi-rig time synchronization (each rig
free-runs on its own capture thread/rate today) is also out of scope
until MP-01 actually needs frame-synchronized multi-camera fusion.

## License

MIT — see [`LICENSE`](LICENSE).
