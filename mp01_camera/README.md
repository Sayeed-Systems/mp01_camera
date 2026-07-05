# mp01_camera/ (Python package)

The actual implementation, laid out by architectural layer (see the
diagram in the top-level [`README.md`](../README.md#architecture)):

| Layer | Files | Imports `rclpy`? |
|---|---|---|
| **ROS** | `camera_node.py`, `camera_viewer_node.py`, `stream_server_node.py` | Yes — the only layer that does |
| **Orchestration** | `camera_manager.py`, `diagnostics.py` | No |
| **Domain** | `stereo_camera.py`, `image_publisher.py`, `camera_types.py`, `utils.py`, `calibration/` | No |
| **Driver** | `drivers/` (`camera_factory.py`, `usb_camera.py`, `csi_camera.py`, `dataset_camera.py`, `rosbag_camera.py`), `camera_interfaces/` | No |
| **Data models** | `models/` (`camera_status.py`, `stereo_frame.py`) | No |

Everything below the ROS layer is plain, hardware-agnostic Python —
independently unit-testable without ROS or a camera attached (see
`../test/`).

## Where to start reading

- New to the codebase? Start at `camera_node.py` — it owns the whole
  acquisition lifecycle and delegates everything else.
- Adding hardware support? See `drivers/camera_factory.py` and the
  "Adding a new driver" section in the top-level README.
- Debugging a capture issue? `stereo_camera.py` (`capture()`,
  `_normalize()`) and `camera_node.py` (`_capture_loop`, the reconnect
  watchdog, the hang watchdog) are where frames actually flow and where
  failures are caught.
