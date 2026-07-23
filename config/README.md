# config/

Runtime configuration for `mp01_camera`.

## `camera.yaml`

Defines every stereo rig under `stereo_rigs:` — `front` (enabled by
default), `landing`, and `rear` (both disabled placeholders). Each rig
entry controls:

- **Driver selection**: `interface` (`usb` | `csi` | `dataset` | `rosbag`) and the params that driver needs (`device_index`, `device_name_match`, `width`, `height`, `fps`, ...)
- **Acquisition behavior**: `split_mode`, `open_retry_attempts`, `open_retry_delay_s`
- **ROS wiring**: `topic_namespace`, `frame_id_left`, `frame_id_right`
- **Optional calibration**: `calibration_file` — enables `camera_info` publishing when set. A relative filename (e.g. `front`'s `"front_stereo_calibration.yaml"`) is resolved against this package's installed `config/` directory at startup (`CameraNode._resolve_calibration_paths`); an absolute path is used as-is.

See the main [`README.md`](../README.md#configuring-a-rig-configcamerayaml)
for the full annotated example and what `device_name_match` buys you.

Loaded by `camera_node.py` at startup via the `config_file` parameter
(defaults to this file's installed location if unset).
