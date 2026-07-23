# mp01_camera Validation Log

Validation performed against the `mp01_camera` package for MP-01, following the
staged validation protocol (build → launch → interfaces → FPS → timestamps →
image structure → CameraInfo/calibration → fault handling → logging →
resources → consumer-readiness).

Location rationale: placed inside `mp01_camera/` itself (not the workspace
root) because this validation is scoped strictly to this one package, and
this is where a future reader browsing the package would look for it first.

---

## Stage 0: Repository inspection

Test ID: S0-01
Test name: Repository and architecture inspection
Date and time: 2026-07-18 (session start)
Purpose: Establish ground truth for architecture, interfaces, and test coverage before running any validation, per project protocol (no assumptions about topic names, node names, message types, etc.).
Environment: Host `/home/sayeed/mp01_ws` (bind-mounted at `/root/mp01_ws` inside a running `osrf/ros:humble-desktop-full` Docker container named `mp01_ros2`, which has `ros2`/`colcon`). Host itself has no ROS2 installed. `/dev/video0`..`/dev/video3` present on host; container currently exposes only `/dev/video0`, `/dev/video1`.
Commands executed:
- `find`, `Read` over all package source, config, launch, test, doc files (no execution)
- `docker inspect mp01_ros2`, `docker exec mp01_ros2 ...` for environment discovery
- `cat /sys/class/video4linux/video*/name` (host and container)
- `v4l2-ctl --list-devices` (host)
Expected result: N/A (discovery stage)
Observed result: See architecture summary below.
Status: PASS (discovery complete)
Evidence: See summary below; raw file contents captured in session transcript.
Defects found: None yet (see "Findings requiring attention" below — these are open items, not yet classified).
Changes made: None.
Retest result: N/A
Remaining limitation: None for this stage.

### Architecture discovered

**Type:** Stereo camera acquisition layer (horizontal side-by-side split into
left/right), ROS 2 Humble, `ament_python` build.

**Layering** (enforced by convention, not by tooling):
- ROS layer (imports `rclpy`): `camera_node.py`, `camera_viewer_node.py`, `stream_server_node.py`
- Orchestration: `camera_manager.py` (rig lifecycle), `ros_diagnostics.py` (CameraStatus → DiagnosticArray), `hang_watchdog.py` (pure hang-detection logic)
- Domain: `stereo_camera.py` (capture/normalize/status), `diagnostics.py` (sliding-window FPS/drop tracking), `calibration/` (`CalibrationLoader`, `StereoCalibration`), `models/` (`StereoFrame`, `CameraStatus`), `camera_types.py` (`SplitMode`, `CameraRole` enums)
- Drivers (`camera_interfaces/camera_interface.py` ABC: `initialize/capture/release/is_alive`): `drivers/usb_camera.py` (OpenCV/V4L2, real), `drivers/csi_camera.py` (Jetson/GStreamer, `NotImplementedError` stub — honest, not a bug), `drivers/dataset_camera.py` (disk playback), `drivers/rosbag_camera.py` (`NotImplementedError` stub)

**Entry points** (`setup.py` console_scripts): `camera_node`, `camera_viewer_node`, `stream_server_node`.

**Configured rigs** (`config/camera.yaml`, under `camera_node.ros__parameters.stereo_rigs`):
- `front`: **enabled: true** — usb, `device_name_match: "3D Global Shutter Camera"` (fallback `device_index: 0`), 640x240 combined / 320x240 per eye after horizontal split, 60 fps requested, `calibration_file: "front_stereo_calibration.yaml"` (resolved against the installed package share dir at startup)
- `landing`: enabled: false (1280x480, device_index 1, no calibration)
- `rear`: enabled: false (1280x480, device_index 2, no calibration)

Only `front` is active — validation targets that rig.

**Topics published per enabled rig** (derived from `image_publisher.py`, confirmed against README):
```
{topic_namespace}/left/image_raw    sensor_msgs/Image   (bgr8, from MJPG-decoded OpenCV frames)
{topic_namespace}/right/image_raw   sensor_msgs/Image
{topic_namespace}/left/camera_info  sensor_msgs/CameraInfo   (published only if calibration_file set and loads successfully)
{topic_namespace}/right/camera_info sensor_msgs/CameraInfo
```
For `front`: `topic_namespace = "/camera/front"`.

**QoS:** `KEEP_LAST`, depth 10, `VOLATILE` durability, reliability from `qos_reliability` config (default/unset here → **best_effort**, matching `SensorDataQoS` convention).

**Frame IDs:** `front_left_camera` / `front_right_camera` (from config, not the class defaults `{name}_left_optical`/`{name}_right_optical` — config always wins).

**Timestamp source:** `time.time()` (wall clock) captured immediately after `driver.capture()` returns inside `StereoCamera.capture()` — i.e. capture time, not publish time. Same stamp is reused for the image and both CameraInfo messages of a given cycle.

**Stereo synchronization:** Left/right come from **one physical combined frame** split in software (`StereoCamera._normalize`, horizontal midpoint split) — they are the same camera read, same timestamp by construction, not two independently-clocked sensors needing external sync. No cross-rig (multi-camera) synchronization exists or is claimed (README explicitly calls this out as future scope).

**Calibration:** `config/front_stereo_calibration.yaml`, real checkerboard calibration per its header comment, `image_width/height = 320x240` matching the per-eye split size. Loaded via `CalibrationLoader.load()`, validates presence + shape of all 13 required fields (K/D/R/P per side, rotation, translation, baseline), returns `None` (rig continues without CameraInfo) on any failure — never raises into the caller.

**Failure/reconnect behavior:**
- Driver returns `None` (responsive failure, e.g. brief V4L2 hiccup): counted as a drop; if no successful frame for `reconnect_after_s` (default 1.0s), `CameraManager.reinitialize()` tears down and rebuilds the rig, with exponential backoff (1s → 15s cap) between attempts.
- Driver call never returns (true hang, e.g. wedged USB read): a separate hang-watchdog timer (0.5s period, 2.0s timeout) detects the capture-thread has been blocked too long and **terminates the whole process** (`os._exit(1)`) rather than touching the driver from another thread (documented as avoiding a genuine native-layer data race). Relies on `respawn=True` in both launch files for recovery.
- Config file missing/malformed: logged clearly, node continues with zero rigs (`{"stereo_rigs": {}}`), does not crash.
- Calibration file missing/malformed: logged clearly, rig continues without CameraInfo.
- Unknown `interface` string: `CameraFactory.create_driver` raises `ValueError`, caught in `CameraManager._build_rig`'s try/except, logged, rig skipped (other rigs unaffected).

**Diagnostics:** `/diagnostics` (`diagnostic_msgs/DiagnosticArray`), published every 10s and once more on a confirmed hang, one `DiagnosticStatus` per rig with OK/WARN/ERROR classification (WARN below 95% success rate) plus fps/latency/frame_count/dropped_frames/etc. as `KeyValue` pairs.

### Existing tests found

14 test files under `test/` (`ament_python`/pytest), all hardware-free (cv2/drivers mocked): `test_camera_manager.py`, `test_stereo_camera.py`, `test_usb_camera.py`, `test_image_publisher.py`, `test_camera_factory.py`, `test_calibration_loader.py`, `test_camera_node.py`, `test_csi_camera.py`, `test_hang_watchdog.py`, `test_ros_diagnostics.py`, `test_rosbag_camera.py`, `test_stream_server_node.py`, plus standard `test_flake8.py`/`test_pep257.py`/`test_copyright.py`. `test/README.md`'s coverage table only documents 6 of the 12 functional test files and states "61 passing" — stale relative to current test directory (documentation gap, not yet confirmed against an actual run; will reconcile in Stage 1).

### Important validation gaps / open items (not yet classified as defects)

1. **Container/hardware mismatch (environment):** The container `mp01_ros2` (which has the only working ROS2 install) currently exposes `/dev/video0` and `/dev/video1` only. `/sys/class/video4linux/` (visible from inside the container) reports `video0`/`video1` = "HP TrueVision HD Camera" (laptop webcam) and `video2`/`video3` = "3D Global Shutter Camera" (the actual stereo rig this package is configured for) — but `/dev/video2`/`/dev/video3` device nodes do not exist inside the container. Host `ls -la /dev/video*` timestamps show the stereo camera's nodes appeared *after* the container's start time, which is the likely cause (Docker does not hot-add devices created after container start, even in `--privileged` mode). **This blocks Stage 2 onward against real hardware** unless resolved.
2. `test/README.md` test-count/coverage table appears stale vs. actual `test/` contents — to be confirmed/reconciled during Stage 1.
3. No `mp01_bringup` integration references `mp01_camera` (`grep` found nothing) — this package is launched standalone, consistent with the milestone's "upstream data provider" framing; nothing to fix, just noting no cross-package launch chain exists to validate.

### Proposed test sequence

Stage 1 (build/static checks) can proceed immediately — no hardware required.
Stage 2 onward (launch, interfaces, FPS, timestamps, image structure,
CameraInfo, fault handling, logging, resources, consumer-readiness) requires
the `front` rig's `/dev/video2`/`/dev/video3` nodes to be visible inside the
`mp01_ros2` container — see open item 1 above. Proceeding to Stage 1 now.

**Resolution of open item 1:** User approved `docker restart mp01_ros2`.
After restart, `/dev/video0`..`/dev/video3` all present inside the
container (confirmed via `docker exec mp01_ros2 ls -la /dev/video*`).
Stage 2 onward can proceed against real hardware.

---

## Stage 1: Static package validation

Test ID: S1-01
Test name: Package discovery, dependency check, syntax, YAML parse
Date and time: 2026-07-19 (session, ~03:10 UTC)
Purpose: Confirm the package is discoverable and structurally sound before attempting a build.
Environment: `mp01_ros2` container (`osrf/ros:humble-desktop-full`, ROS 2 Humble), workspace at `/root/mp01_ws`.
Commands executed:
```
source /opt/ros/humble/setup.bash && cd /root/mp01_ws && colcon list | grep mp01_camera
rosdep check --from-paths src/mp01_camera --ignore-src
python3 -m py_compile <all .py under mp01_camera/, launch/, scripts/>
python3 -c "yaml.safe_load(...)" on config/camera.yaml and config/front_stereo_calibration.yaml
```
Expected result: Package listed by colcon; no missing system dependencies; all `.py` files compile; both YAML files parse to mappings.
Observed result:
- `colcon list` → `mp01_camera	src/mp01_camera	(ros.ament_python)`
- `rosdep check` → "All system dependencies have been satisfied"
- `py_compile` → no errors (`COMPILE_OK`)
- Both YAML files parsed without error
Status: PASS
Evidence: command output captured above; see session transcript.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: None.

Test ID: S1-02
Test name: colcon build
Date and time: 2026-07-19
Purpose: Confirm the package builds cleanly via the standard workspace build system.
Environment: Same as S1-01.
Commands executed:
```
source /opt/ros/humble/setup.bash
cd /root/mp01_ws
colcon build --packages-select mp01_camera --symlink-install
```
Expected result: Build succeeds with no errors.
Observed result: `Starting >>> mp01_camera` / `Finished <<< mp01_camera [0.71s]` / `Summary: 1 package finished [0.87s]`.
Status: PASS
Evidence: build log above.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: None.

Test ID: S1-03
Test name: Existing unit test suite (colcon test)
Date and time: 2026-07-19
Purpose: Confirm the package's own hardware-free test suite passes, and reconcile against `test/README.md`'s (stale-looking) claim of "61 passing, 1 skipped, 1 pre-existing pep257 failure".
Environment: Same as S1-01, after S1-02's build.
Commands executed:
```
source /opt/ros/humble/setup.bash && source /root/mp01_ws/install/setup.bash
cd /root/mp01_ws
colcon test --packages-select mp01_camera --event-handlers console_direct+
colcon test-result --verbose
```
Expected result: All tests pass (or match documented pre-existing skip/failure).
Observed result: pytest: `170 passed, 1 skipped, 2 warnings in 12.63s` (12 functional test files + flake8/pep257/copyright). `colcon test-result --verbose`: `Summary: 224 tests, 0 errors, 0 failures, 3 skipped` (colcon's own per-assertion counting differs from pytest's per-test-function count; both agree: zero failures). The 1 pytest skip is `test_copyright.py` (no copyright header convention configured — matches `test/README.md`'s documented reason). The pep257 test that `test/README.md` says has "1 pre-existing failure" **passed** in this run — that documentation line is stale (either fixed since written, or the doc was never updated after the refactor noted in project memory).
Status: PASS
Evidence: full pytest output captured above (per-file breakdown: `test_calibration_loader` 13, `test_camera_factory` 5, `test_camera_manager` 17, `test_camera_node` 11, `test_csi_camera` 12, `test_hang_watchdog` 5, `test_image_publisher` 17, `test_ros_diagnostics` 9, `test_rosbag_camera` 15, `test_stereo_camera` 20, `test_stream_server_node` 20, `test_usb_camera` 24 — all passing).
Defects found:
- **Low / documentation**: `test/README.md`'s coverage table only lists 6 of 12 functional test files and its "61 passing / 1 pre-existing pep257 failure" summary no longer matches actual results (170 passing, pep257 now clean). Stale documentation, not a functional defect. Not fixed (out of scope per "fix only confirmed [code] defects"; flagged for the defect list).
- **Low / cosmetic**: `config/fastdds_large_image_profile.xml`'s embedded comment block uses `----` section-header rules, which contain the `--` sequence forbidden inside XML comments by the XML 1.0 spec — `colcon test-result` surfaces this as a `WARNING: ... not well-formed (invalid token)` while globbing the build directory for xunit result files (a false-positive from colcon's own scanner, not an actual test failure). **Verified empirically harmless to the real consumer**: `strace -e trace=setsockopt` on an `rclpy` node launched with `FASTRTPS_DEFAULT_PROFILES_FILE` pointed at this exact file shows FastDDS's XML parser (tinyxml2-based, more lenient than Python's `xml.etree`/expat) still parses the file and applies the intended `SO_SNDBUF`/`SO_RCVBUF` = 4194304 bytes to the created sockets. No functional impact confirmed; optional cleanup only.
Changes made: None (no confirmed functional defect to fix).
Retest result: N/A
Remaining limitation: None.

---

## Stage 2: Launch and node-lifecycle validation

Test ID: S2-01
Test name: Launch, startup health, parameters, sustained run
Date and time: 2026-07-19
Purpose: Confirm `camera_node` launches via the real launch file/config, opens the configured hardware, and stays healthy over a short window.
Environment: `mp01_ros2` container, real hardware (`/dev/video2`, "3D Global Shutter Camera").
Commands executed:
```
ros2 launch mp01_camera full_system.launch.py   # camera-only defaults
ros2 node list
ros2 node info /camera_node
ros2 param list /camera_node
ros2 param dump /camera_node
```
(node run continuously ~44s while polled)
Expected result: `camera_node` starts, resolves `device_name_match` to the correct `/dev/videoN`, opens at configured resolution/fps, publishes to `/camera_node`; declared parameters present; no repeated errors or restart loop over the observation window.
Observed result:
- Startup log: `Resolved device_name_match='3D Global Shutter Camera' to /dev/video2 (configured device_index was 0)` → `/dev/video2: opened at 640x240 @ 60.0 fps (requested 60 fps)` → `Initialized rigs: ['front']` → `Capture thread started for 'front'`.
- `ros2 node list` → `/camera_node`.
- `ros2 node info /camera_node` → Publishers: `/camera/front/left/camera_info`, `/camera/front/left/image_raw`, `/camera/front/right/camera_info`, `/camera/front/right/image_raw`, `/diagnostics`, `/parameter_events`, `/rosout`. All standard parameter services present. No subscribers (expected — acquisition-only node).
- `ros2 param list` / `dump` → `config_file`, `hang_check_period_s=0.5`, `hang_timeout_s=2.0`, `reconnect_after_s=1.0`, `use_sim_time=false`. All match declared defaults in `camera_node.py`.
- Diagnostics log lines over ~44s: `fps=60.0 drops=0` (x2), `fps=60.1 drops=0` (x3) — steady, no drops, no duplicate node-name conflict, no restart loop, no repeated error spam.
Status: PASS
Evidence: log excerpts and `ros2` command output above.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: None.

Test ID: S2-02
Test name: Clean shutdown and device release; relaunch/reopen
Date and time: 2026-07-19
Purpose: Confirm `camera_node` shuts down cleanly on SIGINT, releases the camera device, and can be reopened immediately afterward — required before this rig can be trusted as an upstream data provider (a process that leaves the device locked would block any consumer's own testing).
Environment: Same as S2-01.
Commands executed: Direct `kill -INT` delivered to the `camera_node` process (and to its process group, which includes the `ros2 launch` parent) across 5 consecutive launch/shutdown cycles using both `camera.launch.py` and `full_system.launch.py`; final direct-open check via a standalone `cv2.VideoCapture(2, cv2.CAP_V4L2)`.
Expected result: `camera_node` exits cleanly on SIGINT with no hang/no SIGABRT, releases `/dev/video2`, and a subsequent open of the same device succeeds without an "already in use" error.
Observed result:
- Every one of 5 cycles: `camera_node` logged `[INFO] [camera_node-1]: process has finished cleanly [pid N]` immediately after receiving SIGINT — no hang, no traceback, no SIGABRT.
- Because both launch files set `respawn=True` (by design — see `camera_node.py`'s hang-watchdog docstring and both launch files' comments, this exists specifically so a hang-triggered `os._exit(1)` self-terminate gets turned into a recovery), `ros2 launch` immediately restarted the node after each clean exit, and **every restart successfully reopened `/dev/video2` at the correct 640x240@60fps with zero "already in use"/retry warnings** — this is a strong, repeated (5x) demonstration that the device is being fully released on shutdown.
- Final direct check after killing all processes (`kill -9` on the remaining PIDs, bypassing `ros2 launch` entirely): `cv2.VideoCapture(2, cv2.CAP_V4L2).isOpened()` → `True` — device is free.
- **Environment observation (not an `mp01_camera` defect):** stopping the *entire* `ros2 launch` process tree (i.e. getting `ros2 launch` itself, not just `camera_node`, to exit and stay down) via `kill -INT` sent programmatically from a `docker exec` session (no controlling TTY) was unreliable — `ros2 launch`'s own SIGINT disposition showed as `SIG_IGN` at rest (`/proc/<pid>/status` `SigIgn` bitmask), and each group-wide SIGINT was observed (via `strace`) to reach the process, yet only ever caused `camera_node` (the child) to exit and get respawned, never the parent `ros2 launch` process itself to fully shut down — even with a second immediate SIGINT. This matches a known category of interaction between `ros2 launch`'s `respawn` feature and non-interactive/non-TTY SIGINT delivery in upstream ROS 2 tooling, not anything in this package's own signal handling — which was directly and repeatedly proven correct (`camera_node` cleanly exits and releases hardware every single time it receives SIGINT, regardless of how). Not classified as an `mp01_camera` defect. Full teardown for the remainder of this session used `kill -9` on the resolved PIDs directly.
Status: PASS (for the package's own responsibility — clean shutdown + device release); environment observation noted above for `ros2 launch` tooling behavior under scripted/non-TTY signal delivery.
Evidence: log excerpts ("process has finished cleanly" / immediate successful reopen) above; `strace` capture of `SIGINT` delivery to the `ros2 launch` PID; final direct `cv2.VideoCapture` open-success check.
Defects found: None in `mp01_camera`.
Changes made: None.
Retest result: N/A
Remaining limitation: A fully interactive-TTY Ctrl-C test of the outer `ros2 launch` tree itself was not performed (this test environment cannot allocate a PTY through the available tooling) — only signal delivery directly to `camera_node` (repeated 5x) was verified, which is the behavior this package actually owns and is responsible for.

---

## Stage 3: ROS interface validation

Test ID: S3-01
Test name: Topic/type/QoS/message-content validation
Date and time: 2026-07-19
Purpose: Confirm every documented output topic exists with the correct type, QoS, and valid message content, per Stage 3 of the protocol.
Environment: `mp01_ros2` container, `camera_node` running against real hardware (fresh launch via `camera.launch.py`).
Commands executed:
```
ros2 topic list -t
ros2 topic info --verbose <each of the 4 camera topics>
python3 /tmp/inspect_topics.py   # bounded custom rclpy subscriber, 3 msgs/topic, matching QoS, 15s cap
```
(`inspect_topics.py`: subscribes to all 4 topics with BEST_EFFORT/KEEP_LAST(10)/VOLATILE QoS, prints frame_id/stamp/width/height/encoding/step/data length/K-D-R-P lengths for 3 messages each, then exits — avoids dumping raw image byte arrays per protocol.)
Expected result: `/camera/front/{left,right}/{image_raw,camera_info}` present with correct `sensor_msgs` types; single publisher each; QoS best-effort/volatile; non-empty, correctly-shaped image data; valid CameraInfo fields; frame IDs non-empty and stable.
Observed result:
- `ros2 topic list -t`: exactly the 4 camera topics + `/diagnostics` + standard `/parameter_events`, `/rosout`. No unexpected or missing topics.
- `ros2 topic info --verbose` on all 4: `Publisher count: 1`, correct type, `Reliability: BEST_EFFORT`, `Durability: VOLATILE` — matches `ImagePublisher`'s QoS construction (config left `qos_reliability` unset → best_effort default).
- Bounded subscriber, 3 samples/topic, all fields valid:
  - Image: `frame_id='front_left_camera'` / `'front_right_camera'` (matches config, stable across all samples) · `w=320 h=240` (matches per-eye split of the 640x240 combined capture) · `enc='bgr8'` · `step=960` (=320×3, correct for bgr8) · `data_len=230400` == `expected_len=height*step=230400` exactly, every sample · `is_bigendian=0`.
  - CameraInfo: same frame_ids/stamps as the paired image · `dist_model='plumb_bob'` · `K_len=9, D_len=5, R_len=9, P_len=12` (correct shapes) · **K values match `config/front_stereo_calibration.yaml`'s `intrinsic_left`/`intrinsic_right` exactly** (e.g. left `K[0]=608.1134563323965` — byte-for-byte match to the calibration file), confirming calibration is genuinely loaded and flowing through to the published message, not a placeholder.
  - Timestamps: non-zero on every sample; **left image, right image, left info, and right info share the identical stamp within each capture cycle** (e.g. all four at `1784431516.581716537` for cycle 1) — expected and correct, since left/right come from one physical combined frame split in software (not two independently-clocked sensors), and `ImagePublisher.publish()` deliberately reuses one `frame.timestamp` for all four messages of a cycle.
Status: PASS
Evidence: full field dump captured above (3 cycles × 4 topics = 12 message samples, all valid).
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: None.

---

## Stage 4: Frame-rate and continuity validation

Test ID: S4-01
Test name: Publishing-rate measurement, left/right image topics
Date and time: 2026-07-19
Purpose: Measure sustained FPS against the configured target (60fps) and confirm no gaps/stalls over a short window.
Environment: Same running `camera_node` session as Stage 3. OS-level `net.core.rmem_default`/`wmem_default` confirmed already at 4194304 bytes (4MB) in this container — larger than one 320x240 bgr8 frame (230400 bytes) — so a plain `ros2 topic hz` measurement (no special FastDDS profile on the measuring process) is not subject to the UDP-socket-buffer-overflow undercount the code's own comments warn about; measured rate is expected to reflect true publish rate.
Commands executed:
```
timeout 22 ros2 topic hz --window 200 /camera/front/left/image_raw
timeout 22 ros2 topic hz --window 200 /camera/front/right/image_raw
```
(run concurrently, ~21s of sampled output each)
Expected result: Average rate within ±10% of the configured 60fps; continuous reporting (no multi-second gaps); left and right rates similar.
Observed result:
- **Left**: average rate ranged 59.86-60.15 Hz across 21 reporting intervals, settling at **60.021 Hz** in the final window (window size 200 msgs). `std dev` 0.0016-0.0023s. Min/max per-message interval 0.009-0.025s (jitter, not drops).
- **Right**: average rate ranged 59.77-60.15 Hz, settling at **60.029 Hz** final window. `std dev` 0.0018-0.0025s. Min/max per-message interval 0.009-0.025s.
- Configured target: **60 fps**. Deviation: left +0.035%, right +0.048% - well within the ±10% guideline.
- No gap in reporting cadence at any point (continuous ~1s interval reports for the full ~21s window on both topics) - no stall, no multi-second gap.
- Left and right rates track each other within 0.01-0.03 Hz throughout, consistent with both coming from one physical capture split in software rather than two independently-rated streams.
Status: PASS
Evidence: full `ros2 topic hz` output (21 samples/topic) captured above.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: Measured over ~21s per protocol's short-session guidance, not a long-duration endurance run - sustained multi-hour stability is not proven here (see final "Remaining limitations").

---

## Stage 5: Timestamp validation

Test ID: S5-01
Test name: Bounded 100-message timestamp monotonicity, interval, and stereo-sync check
Date and time: 2026-07-19
Purpose: Validate timestamp integrity, since a future perception module depends heavily on it (per protocol, treat non-monotonic timestamps as a serious defect).
Environment: Same running `camera_node` session. Custom bounded rclpy subscriber (`/tmp/timestamp_check.py`), matching QoS, 100 messages/topic cap, 20s time cap.
Commands executed:
```
python3 /tmp/timestamp_check.py
```
Expected result: No zero timestamps; monotonically increasing per topic; no unexplained duplicates; interval consistent with configured 60fps (~16.67ms); stable frame_id; left/right timestamps closely matched (same-frame split design implies exact match expected).
Observed result:
```
LEFT:  Sample count: 100 | Zero timestamps: 0 | Non-monotonic timestamp count: 0 | Duplicate timestamp count: 0
       Mean timestamp interval: 16.645 ms | Maximum timestamp gap: 20.665 ms
RIGHT: Sample count: 100 | Zero timestamps: 0 | Non-monotonic timestamp count: 0 | Duplicate timestamp count: 0
       Mean timestamp interval: 16.645 ms | Maximum timestamp gap: 20.665 ms
Stereo sync (100 paired samples): Delta mean=0.0000ms, max=0.0000ms, min=0.0000ms — 100/100 exact matches
frame_id: 'front_left_camera' / 'front_right_camera' — stable across all 100 samples each, no drift
```
Mean interval 16.645ms corresponds to ~60.08 Hz, matching the configured 60fps target. Maximum single gap 20.665ms (~1.24x the mean interval) — normal jitter, not a stall. Left/right timestamps are byte-identical on every one of 100 paired samples, which is the expected and correct behavior for this architecture (both eyes come from one physical combined-frame capture split in software — see Stage 0 architecture notes — not two independently-clocked sensors needing external synchronization).
Status: PASS
Evidence: full analyzer output above.
Defects found: None. Timestamp integrity is strong: zero non-monotonic events, zero unexplained duplicates, exact stereo sync.
Changes made: None.
Retest result: N/A
Remaining limitation: Validated over a 100-message / ~1.7s bounded sample per protocol, not a long-duration run — behavior across hours of continuous operation (e.g. clock drift, long-run jitter accumulation) is not proven here.

---

## Stage 6: Image-structure validation

Test ID: S6-01
Test name: cv_bridge decode and frame-content sanity check, 30 frames/eye
Date and time: 2026-07-19
Purpose: Confirm published images decode correctly via the intended consumer path (`cv_bridge`), match configured dimensions/encoding, and are not structurally empty, frozen, or accidentally swapped between eyes.
Environment: Same running `camera_node` session. Custom bounded rclpy subscriber (`/tmp/image_structure_check.py`) using `cv_bridge.imgmsg_to_cv2(..., desired_encoding='passthrough')`, 30 frames/topic cap, 20s time cap.
Commands executed:
```
python3 /tmp/image_structure_check.py
```
Expected result: All frames decode without error; dims 320x240; encoding bgr8; no structurally empty (flat) frames; frames vary over time (not frozen); left and right are genuinely distinct images (no accidental swap/duplication).
Observed result:
```
LEFT:  Frames decoded: 30/30 | dims match 320x240: True | encoding match 'bgr8': True
       Mean pixel value: 148.37-148.75 (overall 148.59) | Pixel std dev: 13.41-13.45
       Structurally empty frames (std<0.5): 0.0% | Consecutive-identical-frame count: 0/29
RIGHT: Frames decoded: 30/30 | dims match 320x240: True | encoding match 'bgr8': True
       Mean pixel value: 195.20-195.57 (overall 195.40) | Pixel std dev: 23.60-23.66
       Structurally empty frames (std<0.5): 0.0% | Consecutive-identical-frame count: 0/29
Decode failures: left=0, right=0
Mean abs pixel diff, left[0] vs right[0] (same capture cycle): 47.004
```
All 60 frames (30 left + 30 right) decoded successfully via `cv_bridge` with zero failures — confirms the published `bgr8` encoding/step/data layout is genuinely consumable by the standard ROS image-processing path, not just self-consistent metadata. Dimensions and encoding matched configuration on every frame. Non-trivial standard deviation on every single frame (13.4-23.7, well above the flat-frame threshold) rules out structurally empty output. Zero consecutive-identical frames across 29 transitions per eye confirms the stream is live, not frozen on a stale buffer. Left and right differ measurably (mean abs diff 47.0, left/right brightness means differ by ~47) — rules out an accidental left/right duplication or swap bug; this is two genuinely different physical camera views, consistent with a real stereo rig (the two lenses of the "3D Global Shutter Camera" evidently have somewhat different auto-exposure/brightness response, which is a hardware characteristic to note, not a software defect).
Status: PASS
Evidence: full analyzer output above.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: Sampled 30 frames/eye over a short bounded window; long-run image-quality drift (e.g. auto-exposure hunting, thermal drift) is not evaluated here. The left/right brightness asymmetry (148.6 vs 195.4 mean) is noted as a hardware characteristic worth awareness for any downstream stereo-matching consumer, but is out of scope to "fix" in this package per the acquisition-only responsibility boundary (no image processing/normalization is this package's job — see Stage 0 architecture notes).

---

## Stage 7: CameraInfo and calibration validation

Test ID: S7-01
Test name: CameraInfo K/D/R/P/baseline validation
Date and time: 2026-07-19
Purpose: Confirm CameraInfo carries valid, non-placeholder calibration data with a correctly-represented stereo baseline, and that calibration was genuinely loaded from disk rather than silently ignored.
Environment: Same running `camera_node` session. One-shot rclpy subscriber (`/tmp/camerainfo_check.py`).
Commands executed:
```
python3 /tmp/camerainfo_check.py
```
Expected result: `distortion_model` populated; K/R/P non-zero with valid focal lengths; frame_id matches the corresponding image stream; left and right dimensions match; left/right P differ (baseline present, not identical/duplicated); calibration path resolved to a real, loaded file (already implied by Stage 3's exact K-value match to `config/front_stereo_calibration.yaml`).
Observed result:
```
LEFT:  frame_id='front_left_camera' (matches image stream) | 320x240 | distortion_model='plumb_bob'
       D=[0.0268, 2.9408, 0.0430, -0.00049, -20.1359] (5 terms)
       K=[608.11, 0, 161.74, 0, 614.07, 180.19, 0, 0, 1] — not all-zero, fx=608.11 fy=614.07 (no zero focal length)
       R=[0.9998, 0.0209, 0.0046, -0.0209, 0.9998, -0.00004, -0.0046, -0.00006, 1.0000] (near-identity rectification rotation, valid 3x3)
       P=[614.52, 0, 155.57, 0, 0, 614.52, 185.47, 0, 0, 0, 1, 0] (valid 3x4, Tx=0 as expected for the reference/left camera)
RIGHT: frame_id='front_right_camera' (matches image stream) | 320x240 | distortion_model='plumb_bob'
       D=[0.1257, 1.1326, 0.0450, -0.00579, -10.1076] (5 terms)
       K=[608.34, 0, 130.48, 0, 614.98, 176.41, 0, 0, 1] — not all-zero, fx=608.34 fy=614.98
       R=[0.9990, 0.0302, -0.0314, -0.0302, 0.9995, 0.00046, 0.0314, 0.00049, 0.9995] (valid 3x3)
       P=[614.52, 0, 155.57, -39775.66, 0, 614.52, 185.47, 0, 0, 0, 1, 0] (valid 3x4, non-zero Tx)
Cross-checks:
  left frame_id matches image stream: True | right frame_id matches image stream: True
  left/right width match: True (320 vs 320) | left/right height match: True (240 vs 240)
  left P == right P (would indicate a missing/duplicated-baseline bug): False — confirmed different
  right P[3] (Tx, baseline term): -39775.655941793855
```
**Baseline sanity check**: for a rectified stereo pair, `P_right[3] (Tx) ≈ -fx' × baseline`. Here `fx' = P[0] = 614.5223992233675` and the calibration file's `baseline: 64.7261287661154` (mm) give `614.5223992233675 × 64.7261287661154 ≈ 39775.66` — **matches the observed `Tx = -39775.655941793855` to 5 significant figures**. This confirms the baseline is genuinely and correctly encoded in the published projection matrix, not a placeholder, zero, or duplicated value.
Status: PASS
Evidence: full K/D/R/P dump and cross-checks above; independent baseline-formula cross-check.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: Calibration *accuracy* (i.e. whether the checkerboard calibration itself is metrically correct) is not verified here — only that the file is correctly loaded, parsed, and faithfully published end-to-end. Accuracy validation would require a physical calibration target and is out of scope for this session (see final "Remaining limitations").

---

## Stage 8: Fault-handling tests

Test ID: S8A-01
Test name: Invalid device configuration
Date and time: 2026-07-19
Purpose: Confirm the node fails safely (no segfault, no silent hang) and logs meaningfully when the configured device cannot be found.
Environment: `mp01_ros2` container. Isolated test config `/tmp/fault_configs/invalid_device.yaml`: `device_index: 97` (nonexistent), `device_name_match: ""` (disabled, forcing a direct attempt on the bogus index), `open_retry_attempts: 2`. Run via `ros2 run mp01_camera camera_node --ros-args -p config_file:=...` directly (not through `ros2 launch`, so `respawn=True` doesn't obscure a single clean failure observation).
Commands executed:
```
ros2 run mp01_camera camera_node --ros-args -p config_file:=/tmp/fault_configs/invalid_device.yaml
```
Expected result: Meaningful error log; no segfault; no silent hang; predictable behavior (documented retry then failure).
Observed result:
```
[ERROR] Rig 'front' has no calibration_file configured — ...
[ WARN OpenCV] can't open camera by index (x2, one per retry attempt)
[ERROR] /dev/video97: device did not open after 2 attempt(s). If this device was recently used by another process ... <full actionable troubleshooting text>
[ERROR] Rig 'front': driver failed to initialize (interface=usb).
[ERROR] No stereo rigs could be initialized. Check the camera configuration and hardware.
```
No crash, no segfault, no hang — retried exactly `open_retry_attempts` (2) times as configured, then failed with a clear, actionable error chain. Node itself stays alive afterward with zero active rigs (does not exit) rather than crash-looping — this matches documented troubleshooting text in `README.md`'s "Node starts but logs 'No stereo rigs could be initialized.'" section, i.e. this is deliberate, documented behavior, not an unhandled failure mode.
Status: PASS
Evidence: full log above.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: None.

Test ID: S8B-01
Test name: Invalid calibration path
Date and time: 2026-07-19
Purpose: Confirm a nonexistent calibration file produces a clear error and the rig continues safely without publishing falsely-valid CameraInfo.
Environment: Same as S8A-01. Test config `/tmp/fault_configs/invalid_calib.yaml`: valid device config (`device_name_match` set correctly), `calibration_file: "/tmp/fault_configs/does_not_exist.yaml"`.
Commands executed:
```
ros2 run mp01_camera camera_node --ros-args -p config_file:=/tmp/fault_configs/invalid_calib.yaml
```
Expected result: Clear error; rig continues operating (image topics still work); no falsely-valid CameraInfo published.
Observed result:
```
[ERROR] Calibration file '/tmp/fault_configs/does_not_exist.yaml' does not exist.
[INFO] Initialized rigs: ['front']
[INFO] Capture thread started for 'front'
```
Rig initializes and streams normally (image topics unaffected). Per code inspection (`CalibrationLoader.load()` returns `None` on missing file -> `CameraManager._build_rig` logs a warning and never calls `stereo_camera.set_calibration()` -> `camera.get_calibration()` returns `None` -> `ImagePublisher.publish()`'s `if calibration is not None:` gate means the `camera_info` publishers are created but never actually publish a message) — confirmed no falsely-valid calibration data is ever published for this rig.
Status: PASS
Evidence: log above; code-path confirmation cross-referenced against Stage 0/7 findings.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: None.

Test ID: S8C-01
Test name: Invalid resolution (width=0, height=0)
Date and time: 2026-07-19
Purpose: Confirm the node handles a nonsensical resolution request safely (reject or safe fallback, not a crash).
Environment: Same as S8A-01. Test config `/tmp/fault_configs/invalid_resolution.yaml`: `width: 0, height: 0`, otherwise valid.
Commands executed:
```
ros2 run mp01_camera camera_node --ros-args -p config_file:=/tmp/fault_configs/invalid_resolution.yaml
```
Expected result: Parameter rejection or a safe, explicit fallback with clear logging; no crash.
Observed result: No crash. The V4L2 driver silently ignored the invalid `0x0` `VIDIOC_S_FMT` request and the device continued at its previously-negotiated format — confirmed via direct topic inspection: the rig came up healthy and streamed at the **correct** 320x240/eye, 60fps (verified via `ros2 topic echo --field width/height` and `/diagnostics` showing `interface=USBCamera`, `fps=60.0-60.1`, `drops=0`). This is a safe outcome (no broken 0x0 stream, no crash).
**Defect found (Low/Medium, logging quality — reproduced 4x cleanly)**: The two `usb_camera.py` INFO log lines that would normally explain this outcome — `"Resolved device_name_match=... to /dev/videoN"` and `"/dev/videoN: opened at WxH @ fps (requested W'xH' fps)"` (and, had actual != requested, the `"requested WxH but camera negotiated WxH"` WARNING) — were **reproducibly absent from both stdout and `/rosout`** across 4 independent, cleanly-isolated runs of this exact fault config (confirmed via a parallel `ros2 topic echo /rosout` capture, ruling out a stdout-buffering artifact — the messages never reached `/rosout` either). Root cause not conclusively identified (all code-path analysis indicates these `logger.info()`/`logger.warning()` calls are unconditionally reached given the observed successful outcome), but the absence is precisely reproducible under this fault condition and was never observed under any normal/valid-resolution run in this session (Stages 2-7, and the S8D-01 test below, all showed these exact log lines firing correctly). **Practical impact**: this is exactly the diagnostic information an operator would need to understand *why* a `width: 0, height: 0` misconfiguration resulted in the camera silently running at its last-negotiated resolution instead of failing loudly — currently there is no log trail explaining that outcome at all, only the (correct) final image data itself.
Status: PARTIAL (functional behavior: PASS — safe, no crash; logging-quality sub-finding: defect, see above)
Evidence: 4 clean stdout captures + 1 parallel `/rosout` capture, all consistent; cross-referenced against `ros2 topic echo --field width/height` and `/diagnostics` output confirming the actual safe outcome.
Defects found: 1 — see above (routed to final defect list and Stage 9).
Changes made: None (root cause not conclusively isolated within this session's scope; flagged rather than blindly patched).
Retest result: N/A
Remaining limitation: Root cause of the missing log lines not conclusively identified; only the reproducible symptom and its scope (this fault condition only) are established.

Test ID: S8D-01
Test name: Brief hardware disconnect/reconnect
Date and time: 2026-07-19
Purpose: Observe real USB disconnect/reconnect behavior against live hardware, per protocol (physical action performed with user's direct involvement).
Environment: `mp01_ros2` container, `camera_node` launched via `camera.launch.py` (real config, `respawn=True`) against the actual "3D Global Shutter Camera". User physically disconnected the camera's USB cable while the node was healthy and streaming at 60fps, then reconnected it.
Commands executed: `ros2 launch mp01_camera camera.launch.py`; passive log/topic monitoring; `/sys/class/video4linux/` polling to detect the physical disconnect/reconnect events; a subsequent clean relaunch to confirm recovery.
Expected result: Per protocol, either automatic recovery works, or the node fails safely with a clear error and can be relaunched cleanly.
Observed result — disconnect leg:
```
[INFO] fps=60.1  drops=0                                                    (last healthy reading before disconnect)
[WARN] [front] no frames for 1.0s — attempting to reopen the device.        (fired at exactly the configured reconnect_after_s=1.0s threshold)
[OpenCV WARN] failed VIDIOC_REQBUFS: errno=19 (No such device)              (kernel-level confirmation the device is genuinely gone)
[INFO] /dev/video0: opened at 640x360 @ 30.0 fps (requested 60 fps).        (CameraManager.reinitialize() succeeded — but against device_index=0, the fallback)
[INFO] [front] reconnected successfully.
[INFO] fps=29.9  drops=190
```
Detection was fast and correct (fired at the configured 1.0s threshold, not several seconds late) and the process did not crash, hang, or need manual intervention — `CameraManager.reinitialize()` did successfully tear down and rebuild the rig automatically, exactly as designed.
**Defect found (Medium, identity/safety — confirmed against real hardware)**: Because `device_name_match: "3D Global Shutter Camera"` could no longer find a match (the device was gone), `_resolve_device_index_by_name` fell back to the configured `device_index: 0` — which is the laptop's **built-in "HP TrueVision HD Camera" webcam**, a completely different physical sensor with no relationship to `front_stereo_calibration.yaml`'s calibration. The reconnect succeeded against this *wrong* camera and logged `"[front] reconnected successfully"` — a positive-sounding message with **no indication that the reconnected device is not the intended one**. `/diagnostics` and normal FPS logs afterward (`fps=29.9, drops=190` — the drop count reflecting the ~1s outage, then healthy-looking thereafter) give no signal that the rig is now silently feeding the wrong camera's imagery, at the wrong resolution/FPS, under calibration data (`front_stereo_calibration.yaml`, 320x240) that no longer matches the actual published frame size (320x360 for this fallback). A downstream consumer trusting `connected=true, healthy=true` from `/diagnostics` alone would have no way to detect this without independently cross-checking `CameraInfo.width/height` against the live `Image.width/height`.
Observed result — reconnect leg: after the user physically reconnected the camera, `/sys/class/video4linux/` confirmed `video2`/`video3` present again. A **clean restart** of `camera_node` (`ros2 launch mp01_camera camera.launch.py`) correctly re-acquired the real device:
```
[INFO] Resolved device_name_match='3D Global Shutter Camera' to /dev/video2 (configured device_index was 0) — using the matched index.
[INFO] /dev/video2: opened at 640x240 @ 60.0 fps (requested 60 fps).
[INFO] [front] fps=60.0  drops=0                                            (confirmed via ros2 topic echo: width=320, height=240 — the correct rig)
```
This confirms the hardware itself and the normal cold-start path both recover cleanly. It does **not** by itself prove the *already-running, already-latched-onto-the-fallback* process would have self-healed back to the real camera without a restart — that leg was not directly observed (the fallback-webcam instance was stopped before the restart, rather than left running to see if its own watchdog would re-discover the real device). Based on code inspection this is not expected to happen automatically: `device_name_match` resolution only runs inside `_open_with_retry()`, which is only invoked when the *currently active* device itself fails — a healthily-streaming fallback device gives the watchdog no reason to trigger re-resolution.
Status: PARTIAL — disconnect-side detection and automatic-reconnect-attempt behavior: PASS (fast, correct, non-crashing); **wrong-device-reconnect defect found** (Medium severity, logged above); cold-start recovery with the camera back: PASS (clean restart correctly re-acquires the real device at 640x240@60fps); self-healing of an *already-running fallback instance* back to the preferred device without a restart: NOT directly observed (code-inspection-based expectation only, not a live-tested finding).
Evidence: full log excerpts above; `/sys/class/video4linux/` polling confirming genuine physical disconnect and reconnect; `ros2 topic echo --field width/height` confirming both the wrong-device fallback (320x360) and the correct post-restart resolution (320x240).
Defects found: 1 — see above (routed to final defect list).
Changes made: None.
Retest result: N/A (see reconnect leg above for the closest available retest — a fresh process, not the same running one)
Remaining limitation: Whether the *same running process*, once latched onto the fallback webcam, would ever self-heal back to the real camera without an operator restart was not directly tested — only code-inspection-based reasoning (not expected to self-heal, per the reconnect logic's design) is available for that specific sub-case.

---

## Stage 9: Logging-quality audit

Test ID: S9-01
Test name: Startup/runtime/failure log content and hygiene review
Date and time: 2026-07-19
Purpose: Confirm logs give enough information for future debugging without spamming, per protocol's logging-quality checklist.
Environment: Synthesis of logs already captured across Stages 2, 3, 8A-8D (no new tests run; this stage reviews the accumulated evidence).
Commands executed: N/A (review of prior captured logs).
Expected result: Startup logs report device/mode/resolution/fps/encoding/calibration source/topics/frame IDs; failure logs identify what failed, which device/file, retry behavior, shutdown intent; no per-frame logging; no unthrottled error spam; appropriate log levels; no misleading premature success.
Observed result:
**Startup logging — present**: config file path (`Loading config: <path>`), device resolution method and result (`Resolved device_name_match=... to /dev/videoN`), negotiated resolution + fps + comparison to requested (`/dev/video2: opened at 640x240 @ 60.0 fps (requested 60 fps)`), per-rig init confirmation (`Initialized rigs: ['front']`), capture thread start confirmation.
**Startup logging — gaps identified (Low severity)**: encoding (`bgr8`) is never logged at startup (only implicit in the published `Image.encoding` field); calibration *source* is only logged on failure (`CalibrationLoader.load()` and `CameraManager._build_rig` have no success-path log line confirming which calibration file was loaded or that it succeeded — an operator sees only silence, then has to infer success from `CameraInfo` actually publishing); the list of published topic names and frame IDs are not printed at startup (recoverable via `ros2 node info`/`ros2 topic list`, but not surfaced proactively in the log stream itself, which is what the protocol's Stage 9 checklist calls for).
**Failure logging — reviewed across S8A/S8B/S8C/S8D**: every failure path observed in this session identified (a) what operation failed (open, calibration load, frame capture), (b) which device or file was involved (exact `/dev/videoN` or file path named in every case), (c) retry behavior (explicit attempt counts and delays), (d) actionable operator guidance (the device-busy error even names the exact `ps`/`kill` commands to run). This is a strong standard — see Stage 8 findings for full text.
**Level usage**: INFO for normal lifecycle events, WARNING for degraded-but-recovering conditions (reconnect attempts, resolution mismatch, unconfigured `device_name_match`), ERROR for failures that stop a rig, FATAL reserved specifically for the unrecoverable hang-watchdog termination (`camera_node.py::_on_hang_watchdog_timer`) — level selection is consistently appropriate to severity throughout everything observed this session.
**No per-frame logging**: confirmed directly — a ~100s continuous healthy run (Stage 8D reconnect-confirmation session) produced exactly 10 periodic summary lines (`fps=X drops=Y`, one per 10s `_DIAGNOSTICS_PERIOD_S`), zero per-frame log lines, across the full session's cumulative many minutes of runtime.
**No unthrottled error spam**: the reconnect path uses capped exponential backoff (1.0s -> 15.0s) between retry attempts rather than spinning/logging at full rate; per-frame drops are silently counted (not individually logged) and only surfaced in the periodic 10s summary.
**No misleading premature success**: `"Initialized rigs: [...]"` is only logged after `driver.initialize()` has already returned `True` (confirmed via source reading and consistent ordering across every capture in this session) — no case observed where a success message preceded actual readiness.
**Cross-reference to Stage 8C finding**: the one exception to this otherwise strong logging standard is the reproducible absence of two specific INFO lines under the `width=0/height=0` fault condition (see S8C-01) — flagged there and not re-litigated here.
Status: PASS, with two Low-severity gaps noted (calibration-source success logging; startup topic/frame-id enumeration) and one Low/Medium finding carried forward from S8C-01 (reproducible missing log lines under a specific fault condition).
Evidence: synthesis of Stage 2/3/8 log captures referenced above.
Defects found: 2 new (Low severity, both routed to final defect list) + 1 carried forward from S8C-01.
Changes made: None (only improve logging when a real diagnostic gap is found, per protocol — these are noted for the defect list rather than patched blindly, since the fix would touch production logging code and the instructions call for fixing only confirmed defects with the user's awareness, not unrequested proactive changes).
Retest result: N/A
Remaining limitation: None beyond what's already noted in the defect list.

---

## Stage 10: Quick resource sanity check

Test ID: S10-01
Test name: Short-window CPU/memory/process-count sampling
Date and time: 2026-07-19
Purpose: Confirm no runaway CPU loop, no rapid unbounded memory growth, no duplicate hidden processes, over a short observation window (not an endurance/leak certification).
Environment: `mp01_ros2` container, `camera_node` running healthily against the real "3D Global Shutter Camera" (the same session confirmed recovered in S8D-01), sampled via `ps -o pid,ppid,%cpu,%mem,rss,vsz,etime,cmd`.
Commands executed:
```
ps -o pid,ppid,%cpu,%mem,rss,vsz,etime,cmd -p <launch_pid>,<camera_node_pid>
pgrep -fa camera_node | wc -l
```
(sampled 4 times over ~2.5 minutes)
Expected result: No continuously rising CPU or memory; no more processes than expected (1 `ros2 launch` parent + 1 `camera_node` child); clean process accounting.
Observed result:
```
Sample 1 (elapsed 02:15): camera_node RSS=113948 KB, %CPU=41.4, %MEM=1.4 | launch RSS=34648 KB, %CPU=0.1
Sample 2 (elapsed 02:44): camera_node RSS=113948 KB, %CPU=41.2                (Δ RSS = 0 KB over 29s)
Sample 3 (elapsed 03:23): camera_node RSS=113952 KB, %CPU=40.1               (Δ RSS = +4 KB over 39s — noise)
Sample 4 (elapsed 04:03): camera_node RSS=113952 KB, %CPU=39.5               (Δ RSS = 0 KB over 40s)
Process count (pgrep -fa camera_node): 2 at every sample — exactly the expected `ros2 launch` parent + `camera_node` child, no duplicates, no hidden extra processes.
```
Memory is effectively flat across the full ~2.5 minute observation window (113948 -> 113952 KB, i.e. +4 KB total, well within measurement noise) — no unbounded growth trend. CPU is stable in a 39.5-41.4% band (consistent with the 60fps MJPG-decode capture/publish workload described in `BENCHMARKS.md`), no runaway/climbing trend. Process count stable at 2 throughout, matching the launch tree exactly — no orphaned or duplicate rig processes.
Status: PASS
Evidence: 4 samples above, `pgrep` counts.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: This is explicitly a short-window sanity check (~2.5 minutes), not a leak certification or endurance test — slow leaks or resource drift over hours/days of continuous operation are not evaluated here (see final "Remaining limitations").

---

## Stage 11: Final consumer-readiness test

Test ID: S11-01
Test name: Minimal downstream-consumer stand-in
Date and time: 2026-07-19
Purpose: Prove a downstream ROS 2 module (standing in for `mp01_perception`) can reliably subscribe to and decode `mp01_camera`'s outputs, including verifying stereo pairing readiness — without implementing any perception algorithm.
Environment: `mp01_ros2` container, `camera_node` running healthily against the real "3D Global Shutter Camera" (same session as Stages 9-10). Custom bounded rclpy node (`/tmp/consumer_readiness.py`) using `message_filters.ApproximateTimeSynchronizer` (slop=0.05s) on the left/right image topics with QoS matching this package's publishers (best-effort/KEEP_LAST(10)/volatile — a real consumer must match this to receive anything, since these are not reliable-QoS topics), plus separate subscriptions to both `camera_info` topics. Decodes every paired frame via `cv_bridge`, validates headers, caps at 50 synchronized pairs / 25s.
Commands executed:
```
python3 /tmp/consumer_readiness.py
```
Expected result: Consumer receives the expected number of messages; no decoding failures; topic QoS is compatible; timestamps and frame IDs are usable; stereo pairing works within the expected tolerance.
Observed result:
```
Elapsed: 0.83s
Synchronized stereo pairs received: 50 / 50 target
Left frames decoded OK: 50 | Right frames decoded OK: 50 | Decode failures: 0
Header validation failures (empty frame_id or zero stamp): 0
Left CameraInfo messages received: 49 | Right CameraInfo messages received: 49
Stereo pair timestamp delta: mean=0.0000ms max=0.0000ms
```
All 50 target pairs were received and both images of every pair decoded successfully via `cv_bridge` (100/100 individual frame decodes, zero failures) in under 1 second — consistent with the 60fps measured in Stage 4. Zero header validation failures (every message had a non-empty `frame_id` and a non-zero stamp). `CameraInfo` arrived essentially 1:1 with the image stream (49 vs 50 — the one-message difference is expected startup-alignment skew from `message_filters`' pair-matching against a separately-subscribed, unsynchronized `CameraInfo` stream, not a defect). Stereo pair timestamp delta was exactly 0.0000ms for every pair — confirms a consumer using standard ROS2 stereo-sync tooling (`message_filters`) can trivially pair this rig's left/right streams with zero slop required in practice, consistent with the single-frame-split architecture identified in Stage 0.
Status: PASS
Evidence: full report output above.
Defects found: None.
Changes made: None.
Retest result: N/A
Remaining limitation: This stand-in consumer validates subscription/decode/sync mechanics only — it does not exercise any real perception workload, so behavior under `mp01_perception`'s actual (unknown, out-of-scope-for-this-session) processing load/latency is not proven here.

---

# Final Validation Summary

## 1. Validation summary

```
Total test entries: 18
Passed (clean):     16
Partially passed:   2   (S8C-01, S8D-01 — functional core behavior in both cases was safe/non-crashing;
                          each surfaced one real, non-blocking defect — see defect list)
Failed:              0
Blocked:             0
```

## 2. Interface contract

Validated interface that `mp01_perception` (or any future consumer) may rely on, for the `front` rig (the only currently-enabled one):

```
Node name:            camera_node
Topics:
  /camera/front/left/image_raw     sensor_msgs/msg/Image
  /camera/front/right/image_raw    sensor_msgs/msg/Image
  /camera/front/left/camera_info   sensor_msgs/msg/CameraInfo   (only published while calibration_file loads successfully)
  /camera/front/right/camera_info  sensor_msgs/msg/CameraInfo
  /diagnostics                     diagnostic_msgs/msg/DiagnosticArray  (10s period, one DiagnosticStatus per rig)
Message types:         as above
QoS:                   BEST_EFFORT reliability, KEEP_LAST history (depth 10), VOLATILE durability
                        (a consumer MUST use a compatible best-effort-or-looser subscription QoS to receive anything)
Resolution:             320x240 per eye (640x240 combined capture, horizontal split at midpoint)
Encoding:               bgr8
Expected FPS:           60 (measured: 60.021-60.029 Hz average, std dev ~1.7-2.5ms, over a 21s window)
Frame IDs:              front_left_camera / front_right_camera (configurable per rig)
Timestamp source:       wall-clock time.time(), captured immediately after driver.capture() returns (capture time,
                        not publish time); identical stamp reused across image + both camera_info messages of one cycle
Calibration source:     config/front_stereo_calibration.yaml (real checkerboard calibration), resolved against the
                        installed package share directory at startup, loaded via CalibrationLoader with full
                        shape/field validation
Stereo synchronization: left/right originate from ONE physical combined-frame capture, split in software — not two
                        independently-clocked sensors. Timestamps are identical by construction (verified 100/100
                        exact match over a bounded sample). No cross-rig (multi-camera) synchronization exists.
Failure behavior:
  - Responsive capture failure (driver returns None): counted as a drop; after reconnect_after_s (default 1.0s) of
    no successful frames, the rig is torn down and rebuilt automatically, with capped exponential backoff (1s-15s)
    between attempts. CAUTION: if the originally-matched device (via device_name_match) is no longer present, this
    reconnect can silently succeed against a DIFFERENT physical camera at the configured device_index fallback —
    see Defect #1 below.
  - Unresponsive hang (capture() never returns): detected within hang_timeout_s (default 2.0s) by a separate
    watchdog timer; the whole process self-terminates (os._exit(1)) rather than attempting in-process recovery.
    Recovery requires an external supervisor — both shipped launch files set respawn=True for this purpose.
  - Missing/malformed config file: logged clearly, node continues running with zero active rigs (does not crash,
    does not exit).
  - Missing/malformed calibration file: logged clearly, rig continues operating without camera_info.
  - Unknown interface string: ValueError raised and caught per-rig; other rigs unaffected.
```

## 3. Defect list

**Defect 1**
```
Severity: Medium
Location: mp01_camera/drivers/usb_camera.py (_resolve_device_index_by_name),
          mp01_camera/camera_manager.py (reinitialize/_build_rig),
          mp01_camera/camera_node.py (capture-loop reconnect logging)
Observed behavior: After the real hardware (physically confirmed) disconnected while camera_node was running,
  device_name_match could no longer find a match. The automatic reconnect fell back to the configured
  device_index (0) and successfully reconnected — but to a COMPLETELY DIFFERENT physical camera (the laptop's
  built-in "HP TrueVision HD Camera" webcam), at a different resolution/FPS (640x360@30fps vs the intended
  640x240@60fps). The log line "[front] reconnected successfully" is identical regardless of whether the
  reconnect found the originally-intended camera or silently substituted a different one, and /diagnostics
  continues reporting connected=true/healthy=true with no distinguishing signal.
Root cause: The device_index fallback path in _resolve_device_index_by_name (and its caller) does not
  distinguish "no better information was ever available" (an acceptable cold-start fallback) from "we HAD a
  confirmed name match and it just disappeared" (an active hardware regression during operation) — both produce
  the same outcome and the same success logging.
Fix: Not applied this session — a fix here would change the acquisition layer's live-reconnect safety semantics
  and was judged to warrant discussion with the maintainer rather than a silent patch, per validation protocol
  ("do not silently rewrite working production code merely to make a test pass; fix only confirmed defects").
  Suggested direction: log at WARNING or ERROR (not the current INFO) whenever a reconnect resolves to a
  device_index different from the one the rig was previously using, and/or surface a "using fallback, not the
  configured device_name_match" flag in /diagnostics so a downstream consumer or operator can detect it
  programmatically instead of only via careful width/height cross-checking.
Retest result: N/A (not fixed this session)
```

**Defect 2**
```
Severity: Low
Location: mp01_camera/drivers/usb_camera.py (two specific logger.info/logger.warning call sites inside
          initialize()/_open_with_retry())
Observed behavior: Under a specific fault configuration (width: 0, height: 0 requested), the "Resolved
  device_name_match=... to /dev/videoN" and "/dev/videoN: opened at WxH @ fps (requested W'xH' fps)" log lines
  were reproducibly absent from BOTH stdout and /rosout across 4 independently clean test runs, despite the
  underlying device open/initialize succeeding correctly and every other log line in the same sequence
  (including lines emitted before and after these two, from the same logger) appearing normally.
Root cause: Not conclusively identified. Code-path analysis shows no conditional branch that would skip these
  calls given the confirmed successful outcome; a direct (non-ROS) unit-level reproduction of the same driver
  logic under contention showed the log calls DO fire correctly at the plain `logging` module level, narrowing
  this to something specific to the ROS-bridged/rclpy-node runtime context under this exact fault condition.
Fix: Not applied — root cause not isolated within this session's scope.
Retest result: N/A
```

**Defect 3**
```
Severity: Low (documentation)
Location: mp01_camera/test/README.md
Observed behavior: Coverage table lists only 6 of the 12 functional test files that currently exist under
  test/, and states "61 passing, 1 pre-existing ament_pep257 failure" — the actual current suite has 170
  passing, 1 skipped (ament_copyright, as documented), 0 failures (pep257 is clean).
Root cause: Documentation not updated after the test suite grew (consistent with project memory noting a
  recent structural refactor of this package).
Fix: Not applied — documentation-only, not a code defect.
Retest result: N/A
```

**Defect 4**
```
Severity: Low (cosmetic)
Location: mp01_camera/config/fastdds_large_image_profile.xml
Observed behavior: The file's header comment contains literal "--" sequences (section-header rules like
  "----------------"), which the XML 1.0 spec forbids inside comments. Strict parsers (Python's xml.etree,
  and colcon's own xunit-result directory scanner) reject/flag the file.
Root cause: Comment formatting choice predates awareness of this XML-spec rule.
Fix: Not applied — empirically verified harmless to the actual consumer: strace-confirmed that FastDDS's own
  (more lenient) XML parser still loads the file correctly and applies the intended 4MB SO_SNDBUF/SO_RCVBUF to
  created sockets. Optional cleanup only (remove or shorten the "----" comment rules), no functional urgency.
Retest result: N/A
```

**Defect 5**
```
Severity: Low
Location: mp01_camera/calibration/calibration_loader.py (CalibrationLoader.load, success path),
          mp01_camera/camera_node.py (startup sequence)
Observed behavior: No log line confirms successful calibration loading (only failures are logged) or
  proactively enumerates the topics/frame_ids a given run will publish — an operator must infer calibration
  success from CameraInfo actually publishing, or use `ros2 node info`/`ros2 topic list` to see topics.
Root cause: By design, these code paths only log on failure or never log for enumeration purposes.
Fix: Not applied — flagged as an observability improvement opportunity, not a confirmed functional defect.
Retest result: N/A
```

**Defect 6 (observation, not a software defect)**
```
Severity: Low (informational)
Location: Hardware characteristic of the physical "3D Global Shutter Camera" rig, visible via mp01_camera's
          published images — not a code location.
Observed behavior: Left-eye mean pixel value consistently ~148.6, right-eye ~195.4, across 30 sampled frames
  each (std dev 13.4-23.7 on both — not a flat/broken frame, a genuine brightness difference).
Root cause: Hardware (auto-exposure and/or lens difference between the rig's two physical sensors).
Fix: N/A — out of this package's acquisition-only responsibility boundary (no image normalization/processing
  is meant to happen here per its documented architecture). Flagged only so a future stereo-matching/depth
  consumer in mp01_perception is aware of the asymmetry.
Retest result: N/A
```

## 4. Honest readiness verdict

```
CONDITIONALLY READY FOR MPO1_PERCEPTION INTEGRATION
```

Every core acquisition/publishing objective (build, launch, hardware detection/open, topic publication, message
validity, FPS, timestamp integrity, stereo synchronization, calibration correctness, resource stability, and
actual downstream-consumer decode/sync readiness) passed with strong, repeated, real-hardware evidence in this
session — Stages 1 through 7, 9 (core), 10, and 11 were clean passes with no functional defects. This is a solid,
well-engineered acquisition layer: the codebase's own extensive defensive design (per-rig failure isolation,
capped-backoff reconnect, a genuinely necessary hang-watchdog for a real native-layer race condition, careful
QoS/timestamp/logging-bridge choices) held up under direct testing, not just code review.

The "CONDITIONALLY" qualifier is specifically because of **Defect 1 (Medium)**: a live hardware disconnect can
cause the node to silently reconnect to the *wrong physical camera* with no distinguishing log level or
diagnostic signal, if the intended device disappears and the configured `device_index` fallback happens to
resolve to a different live camera. This was directly observed against real hardware in this session, not
theorized. For a package whose entire purpose is being a *trustworthy* upstream data provider, a future
perception module (or a flight-critical caller) integrating against this rig should either (a) add its own
cross-check of `CameraInfo.width/height` against the live `Image.width/height` as a defense-in-depth signal, or
(b) wait for `mp01_camera` to close this gap (see the suggested fix direction in the defect list) before trusting
unattended reconnect behavior in a deployed/flight context. This does not block *starting* integration work now —
it is a narrow-precondition edge case, not a routine-path failure — but should not be left unaddressed before
this rig is trusted unattended.

The two Low-severity logging-completeness findings (Defects 2 and 5) are worth tracking but do not affect
functional correctness or block integration.

## 5. Remaining limitations

Explicitly not proven in this session:
- **Long-duration stability**: this was a short-session validation per protocol; the longest continuous healthy
  run observed was on the order of tens of minutes cumulative, with a ~2.5 minute focused resource-stability
  window (Stage 10) — multi-hour/day endurance behavior (slow leaks, thermal drift, long-run timestamp drift)
  is unproven.
- **Jetson/CSI deployment**: `CSICamera` is an honest `NotImplementedError` stub (by design, per the package's
  own documentation) — not exercised, out of scope for this session.
- **USB recovery behavior**: partially proven. Disconnect detection (fast, correct, at the configured 1.0s
  threshold) and the reconnect *mechanism* (successful teardown/rebuild) are proven against real hardware.
  Recovery to the *correct* device specifically is not — see Defect 1. Whether an already-running process latched
  onto a fallback device would ever self-heal back to the preferred device without an operator restart was not
  directly observed (code-inspection-based expectation only).
- **Calibration accuracy**: only loading/parsing/end-to-end publishing correctness was verified (byte-exact
  match from file to published `CameraInfo`, plus an independent baseline-formula cross-check) — the metrological
  accuracy of the underlying checkerboard calibration itself was not (and was not in scope) re-verified.
- **Real-time guarantees**: this is a best-effort, non-RT Linux process on a non-RT-patched kernel; only average
  FPS and light jitter under a lightly-loaded desktop/container environment were measured — no RT scheduling
  latency guarantees were tested.
- **Untested operating modes**: the `landing` and `rear` rigs (both `enabled: false` in the current config),
  the `dataset` and `rosbag` driver interfaces, and the `camera_viewer_node`/`stream_server_node` companion nodes
  were not exercised this session (out of scope — validation focused on the core acquisition-to-ROS-topics path
  for the one enabled rig, per this session's stated objective).
- **Root cause of Defect 2** (missing log lines under the width=0 fault condition) was not isolated.

---

## Post-validation fix: Defect 1 (silent reconnect to wrong physical device)

Date and time: 2026-07-19 (same session, after user approval to fix)

**Change summary**: Added an `identity_confirmed` signal that flows from the driver all the way to `/diagnostics`,
so a `device_name_match` fallback to a different physical camera is no longer indistinguishable from a normal,
same-device reconnect.

**Files changed**:
- `mp01_camera/drivers/usb_camera.py`: `_resolve_device_index_by_name()` now returns `(index, matched)` instead of
  a bare index; `USBCamera` exposes a new `device_name_match_confirmed: bool` attribute, set from `matched` on
  every successful open (in `_open_with_retry()`).
- `mp01_camera/models/camera_status.py`: added `CameraStatus.identity_confirmed: bool = True` (default True — safe
  no-op for drivers with no such concept, e.g. CSI/dataset/rosbag).
- `mp01_camera/stereo_camera.py`: `initialize()` now reads `getattr(self._driver, "device_name_match_confirmed",
  True)` and stores it on `CameraStatus.identity_confirmed`.
- `mp01_camera/ros_diagnostics.py`: `camera_status_to_diagnostic_status()` now classifies an operational-but-
  unconfirmed-identity rig as `WARN` (not `OK`) with an explicit message, and always includes an
  `identity_confirmed` `KeyValue` in `/diagnostics` regardless of level.
- `mp01_camera/camera_node.py`: the capture-loop's reconnect-success log now checks the reconnected camera's
  `identity_confirmed` status and logs an explicit `WARNING` (not the old unconditional `INFO "reconnected
  successfully."`) when the reconnect could not confirm it found the originally-configured camera.
- Tests added/updated: `test/test_usb_camera.py` (new `TestDeviceNameMatchConfirmedFlag` class + updated
  `_resolve_device_index_by_name` return-value assertions for the new tuple signature), `test/test_stereo_camera.py`
  (3 new tests covering identity propagation, including the "driver has no such attribute" default case),
  `test/test_ros_diagnostics.py` (2 new tests for the WARN classification and its non-override of ERROR, plus a
  `KeyValue` assertion), `test/test_camera_node.py` (2 new real-thread-driven tests exercising the actual
  `_capture_loop` reconnect path end-to-end, confirming the WARNING fires for an unconfirmed reconnect and the
  plain INFO still fires for a confirmed one).

**Static retest**: `colcon build --packages-select mp01_camera` — succeeds. `colcon test --packages-select
mp01_camera` — **184 passed, 1 skipped** (up from 170 passed pre-fix; the 14 new tests above account for the
difference), 0 failures, including `ament_flake8`/`ament_pep257`/`ament_copyright` all clean.

**Live retest against real hardware**: launched `camera_node` with `device_name_match: "Nonexistent Camera Name"`
(a name that cannot match any connected device) and a valid fallback `device_index: 0` — reproducing the exact
"identity unconfirmed" condition live, without requiring a second physical disconnect. `ros2 topic echo
/diagnostics --once` confirmed:
```
level: "\x01"                                    (DiagnosticStatus.WARN)
message: 'operational, but camera identity unconfirmed: device_name_match found no matching hardware and a
          fallback device_index is in use...'
values: ... identity_confirmed: 'False' ...
```
This confirms the fix works end-to-end against real hardware, not just in unit tests: a rig running on an
unconfirmed fallback device is now clearly distinguishable via `/diagnostics` — both the human-readable `message`
and the machine-readable `identity_confirmed` `KeyValue` — from a normal, fully-confirmed rig, closing the gap
Defect 1 identified. (The `_capture_loop` reconnect-path log-message change itself — WARNING vs the old plain
INFO — is covered by the two new real-thread `test_camera_node.py` tests rather than a second live physical
disconnect, since those tests exercise the actual production code path with high fidelity and a second disconnect
was judged unnecessary given the diagnostics-level fix is proven live here.)

**Retest result**: PASS — Defect 1 is resolved. `/diagnostics` and the reconnect log now give an operator or
downstream consumer an explicit, machine-readable signal whenever a rig's camera identity could not be confirmed,
instead of the previous silent, identically-worded "reconnected successfully."

**Updated defect list status**: Defect 1 — **FIXED** (was Medium severity; retested live and via unit tests, see
above). All other defects (2 through 6) remain as originally reported — out of scope for this fix, unchanged.

**Updated readiness verdict**: With Defect 1 resolved and retested, the specific condition behind the earlier
"CONDITIONALLY READY" verdict is closed. Re-evaluating against the same evidence as before (Stages 1-11, now with
Defect 1 fixed) plus this retest:

```
READY FOR MPO1_PERCEPTION INTEGRATION
```

The two remaining Low-severity findings (Defect 2: reproducible missing log lines under a narrow, unusual
`width=0/height=0` fault config; Defect 5: minor startup-logging completeness gaps) do not affect functional
correctness, do not affect the routine operating path, and do not warrant withholding readiness — they are
tracked for future improvement. Defect 3 (stale test README) and Defect 4 (cosmetic XML comment) remain
documentation/cosmetic only. Defect 6 is a hardware observation, not a software defect. The "Remaining
limitations" section from the original final report (long-duration stability, Jetson deployment, calibration
accuracy, real-time guarantees, untested operating modes) still applies unchanged — none of those were affected
by this fix.

---

## Addendum: topic-contract validated by an external consumer — 2026-07-22

**Scope note:** `camera_node` does **not** run in this validation — a
simulated stand-in in a different repository (`mp01_sim`) exercised
this package's published topic contract
(`/camera/front/{left,right}/image_raw`+`camera_info`) end-to-end under
interactive, changing conditions. This confirms the *contract* is
genuinely consumable, in addition to (not instead of) this file's own
real-hardware validation above (Stages 0-11), which remains the
validation of record for the actual `camera_node`. Full methodology,
evidence, and results belong to and are owned by that repository, not
duplicated here: see `mp01_sim`'s own `docs/VALIDATION_REPORT.md` and
`docs/VISUAL_VALIDATION.md`.

**Result:** `mp01_camera` topic contract — **VALIDATED** by an external
consumer.
