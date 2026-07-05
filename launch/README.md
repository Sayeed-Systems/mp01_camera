# launch/

ROS 2 launch files for `mp01_camera`.

| File | Starts | Use when |
|---|---|---|
| `full_system.launch.py` | `camera_node` + `stream_server_node` (default), optionally `camera_viewer_node` | **Day-to-day default.** One command, everything wired: `ros2 launch mp01_camera full_system.launch.py` |
| `camera.launch.py` | `camera_node` only | You only need topics on the graph, no display of any kind |
| `camera_with_viewer.launch.py` | `camera_node` + `camera_viewer_node` | Legacy variant, superseded by `full_system.launch.py enable_viewer:=true` — kept for backward compatibility |

## `full_system.launch.py` arguments

| Argument | Default | Effect |
|---|---|---|
| `rig` | `front` | Which rig's topics to view/stream — must match an entry in `camera.yaml` |
| `enable_viewer` | `false` | Start `camera_viewer_node` (native `cv2` window, needs `$DISPLAY`) |
| `enable_stream` | `true` | Start `stream_server_node` (browser MJPEG stream) |
| `stream_port` | `8080` | HTTP port for the live stream |
| `stream_fps` | `30.0` | Target streamed frame rate |

Full usage examples in the main [`README.md`](../README.md#quick-start).
