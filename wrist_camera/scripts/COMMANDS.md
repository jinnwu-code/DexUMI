# Wrist Camera Script Commands

Run these from the repository root after activating the environment:

```powershell
conda activate jinn-dexumi
```

Check the project dependency stack:

```powershell
python check_dependencies.py --include-camera --matplotlib-smoke
```

If dependencies are missing or broken, update from the pinned project files instead
of installing unconstrained latest packages:

```powershell
conda env update -f environment.yml --prune
```

## RealSense D405 Capture

List connected RealSense devices:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --list
```

List devices with the raw recorder:

```powershell
python wrist_camera\scripts\record_raw_session.py --list
```

Capture RGB-D frames with preview:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --frames 300 --preview --output-dir wrist_camera\captures\camera_test_output
```

This diagnostic confirms basic RGB/depth streaming. The primary DexUMI-equivalent workflow is the synchronized raw recorder below, where D405 RGB serves as the OAK-1 W `camera_0` wrist observation.

Capture from a specific camera serial number:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --device YOUR_SERIAL --frames 300 --preview --output-dir wrist_camera\captures\camera_0_test
```

Capture with ArUco marker pose estimation:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --aruco --marker-length-m 0.04 --frames 300 --preview --output-dir wrist_camera\captures\camera_aruco_test
```

## Phase 1 ArUco Cube Calibration and 6-DoF Tracking

For a cube with an unknown marker dictionary or unknown face IDs, scan it first:

```powershell
python wrist_camera\scripts\d405_aruco_cube_tracker.py --scan-tags
```

Hold each face nearly square to the camera. Record the dictionary and every ID
reported across the cube's faces, then use those exact values below.

Measure the side of the marker's black square in metres. For a cube with 30 mm
`DICT_4X4_50` markers numbered 0 through 5, learn the cube geometry with:

```powershell
python wrist_camera\scripts\d405_aruco_cube_tracker.py --calibrate-cube --marker-ids 0,1,2,3,4,5 --marker-length-m 0.030
```

In the preview, slowly show every pair of neighboring cube faces together. The
cube can move during calibration. Press `S` only after the display says every ID
is connected to marker 0. Press `R` to discard samples and restart.

After calibration, attach the D405 rigidly to the hand, fix the cube so it cannot
move, and run:

```powershell
python wrist_camera\scripts\d405_aruco_cube_tracker.py --track
```

Press `Z` at the desired starting hand pose. The preview displays absolute pose
in the cube frame and the CSV also stores motion relative to that zero. Press
`Q` to stop and save. Do not move the cube during tracking.

## Original DexUMI iPhone/Record3D Pose Bring-Up

After installing Record3D on an ARKit-capable iPhone, enabling USB Streaming
Mode, installing the Windows Apple/iTunes USB driver, and trusting the computer:

```powershell
python -m pip install record3d==1.4.1
python wrist_camera\scripts\iphone_record3d_pose_probe.py --list
python wrist_camera\scripts\iphone_record3d_pose_probe.py --duration-s 20 --preview
```

This first test logs only the raw iPhone ARKit pose. After it passes, integrate
the same stream with the D405 RGB/depth and encoder timestamps.

## Optional Interactive Object Point Location

This is an optional depth diagnostic, not the original purpose of DexUMI's OAK-1 W camera. Open an RGB-D preview, click the target object, and print/save its selected surface point in metric D405 camera coordinates:

```powershell
python wrist_camera\scripts\d405_object_locator.py --device 335122270271
```

Press `c` to clear the selected point and `q` to quit. Measurements are saved by default to:

```text
wrist_camera\captures\object_locator\locations.jsonl
```

Run a finite center-pixel test without a preview window:

```powershell
python wrist_camera\scripts\d405_object_locator.py --device 335122270271 --frames 30 --center --no-preview --output wrist_camera\captures\object_locator\center_test.jsonl
```

The reported `(X,Y,Z)` is in the aligned D405 optical frame: X right, Y down, Z forward. Converting it to a robot or world coordinate requires a later camera-to-hand/robot calibration.

## LeRobot-Style Raw Data Collection Session

Record D405 RGB video, compressed depth chunks, camera timestamps, and encoder timestamps. This is the main command for data collection before offline pose reconstruction and final LeRobot export:

```powershell
python wrist_camera\scripts\record_raw_session.py --frames 900 --preview --encoder-port COM7 --encoder-baud 230400 --task "test grasp motion"
```

The preview-only framing guide should contain the hand, all fingertips, the task object, and the contact area. It is not written into the RGB training video. The recorder discards 30 camera warm-up frames by default before timestamps and recording begin.

Lower-lag preview mode. This still records every frame, but only shows every third frame in the preview window:

```powershell
python wrist_camera\scripts\record_raw_session.py --frames 900 --preview --preview-every 3 --encoder-port COM7 --encoder-baud 230400 --task "test grasp motion"
```

Buffered FIFO recording mode. This is the recommended mode for serious recordings: RGB video and depth chunks are written by background storage threads while the capture loop keeps grabbing frames.

```powershell
python wrist_camera\scripts\record_raw_session.py --duration-s 30 --frames 999999 --preview --preview-every 3 --diagnostics --video-queue-size 240 --depth-queue-size 64 --depth-writer-threads 8 --encoder-port COM7 --encoder-baud 230400 --task "first synchronized D405 encoder test"
```

Diagnostic mode. This writes `sidecars\camera\timing.parquet` so we can inspect camera wait, video write, depth queue, preview, and total loop time:

```powershell
python wrist_camera\scripts\record_raw_session.py --frames 300 --preview --preview-every 3 --diagnostics --encoder-port COM7 --encoder-baud 230400 --task "diagnostic synchronized D405 encoder test"
```

Record for a fixed duration instead of a fixed frame count:

```powershell
python wrist_camera\scripts\record_raw_session.py --duration-s 30 --frames 999999 --preview --encoder-port COM7 --encoder-baud 230400 --task "test grasp motion"
```

Write CSV tables explicitly. Use this if Parquet support is not installed:

```powershell
python wrist_camera\scripts\record_raw_session.py --frames 900 --preview --encoder-port COM7 --encoder-baud 230400 --table-format csv --task "test grasp motion"
```

Optional Parquet dependency:

```powershell
conda env update -f environment.yml
```

Each session is saved under `wrist_camera\recordings\session_YYYYMMDD_HHMMSS\` using a LeRobot-inspired layout:

```text
meta\info.json
meta\recording_args.json
meta\tasks.parquet or tasks.csv
meta\episodes\chunk-000\file-000.parquet or file-000.csv
data\chunk-000\file-000.parquet or file-000.csv
videos\observation.images.wrist\chunk-000\file-000.mp4
sidecars\camera\intrinsics.json
sidecars\camera\frames.parquet or frames.csv
sidecars\camera\depth_chunks\depth_chunk_*.npz
sidecars\encoder\encoder.parquet or encoder.csv
```

`data\chunk-000\file-000.*` is the training-facing table. It includes LeRobot-style keys such as `timestamp`, `frame_index`, `episode_index`, `observation.state`, `observation.state.raw_encoder`, `task`, plus camera/encoder timestamp fields for synchronization checks.

## Offline Replay GUI

Open the multi-panel replay viewer and choose a session from the dropdown:

```powershell
python wrist_camera\scripts\replay_recording_gui.py
```

Open the latest validated manipulation session directly:

```powershell
python wrist_camera\scripts\replay_recording_gui.py --session wrist_camera\recordings\session_20260703_104414
```

The replay GUI shows the saved RGB video, depth sidecar, scaled encoder bars, frame index, timestamps, and encoder-camera alignment metadata. This validates that the recorded data can be read back offline before we build the final dataset exporter.

By default, the replay GUI recomputes encoder scale bars from saved raw encoder values using `joint_encoder\calibration\ads1256_encoder_calibration_0_1000.json`. This means old recordings can be reviewed with a refined calibration without rewriting the recorded session.

## RGB-D Visual Odometry

Run the integrated motion-test launcher for simultaneous full-rate recording
and a low-latency calibrated hand-frame trace:

```powershell
.\start_d405_motion_test.ps1
```

The integrated launcher has no recording time limit. It continues until you
press `Ctrl+C` once, press `q` in the selected preview, or close the preview.
Do not press `Ctrl+C` again while it is saving and reconstructing the final
trajectory.

During recording, the camera preview remains open and a second window shows a
live isometric 3D hand path with the current hand X/Y/Z axes. The recorder keeps
only the newest frame for the live odometry worker, so slow pose processing does
not block the 30 FPS RGB-D recording. The live path is a low-latency preview and
is saved under `sidecars/camera/live_hand_odometry`. Immediately after stopping,
the launcher creates `live_hand_trajectory_3d.html`, then runs the slower offline
reconstruction and creates the authoritative calibrated HTML as before.

The calibrated hand coordinate convention is right-handed: `+X` points left,
`+Y` points forward through the hand opening, and `+Z` points down. This is the
explicit remap `X_hand=-X_D405`, `Y_hand=Z_D405`, `Z_hand=Y_D405`.

Run the primary marker-free move-and-return calibration. No ArUco marker or
tracked object is used:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --calibration-run
```

Hold still during the first countdown, move slowly and return to the same
starting pose during the middle countdown, and hold still during the final
countdown. A timestamped output folder is created under
`wrist_camera\captures\rgbd_odometry_output`. Inspect `summary.json` for
tracking success and closure drift. The CSV contains metric XYZ, quaternion,
and complete 4x4 world-from-camera poses.

List devices:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --list
```

Run the faster RGB-D odometry test. This captures in a background thread, keeps the newest frame, and downsamples to 320x240 for Open3D odometry:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --frames 600 --preview --async-capture --odom-width 320 --odom-height 240 --status-every 10 --output-dir wrist_camera\captures\rgbd_odometry_output
```

Run odometry with a specific camera serial number:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --device YOUR_SERIAL --frames 600 --preview --async-capture --odom-width 320 --odom-height 240 --status-every 10 --output-dir wrist_camera\captures\rgbd_odometry_output
```

If it is still too slow, process every second frame:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --frames 600 --preview --async-capture --odom-width 320 --odom-height 240 --process-every 2 --status-every 10 --output-dir wrist_camera\captures\rgbd_odometry_output
```

## Offline RGB-D Odometry From A Recording

For a guided recording that deliberately returns to its starting pose, run
full 6-DoF Open3D odometry with start/end loop optimization:

```powershell
python wrist_camera\scripts\offline_rgbd_odometry_from_recording.py --session wrist_camera\recordings\YOUR_SESSION --odom-width 320 --odom-height 240 --backend open3d --method hybrid --max-depth-m 1.0 --optimize-return-loop --status-every 100
```

The final `trajectory.csv` and `poses.npy` are loop-corrected. The original
frame-to-frame trajectory is retained in the `raw_frame_to_frame` subfolder.

Run RGB-D odometry on a saved session instead of a live RealSense stream:

```powershell
python wrist_camera\scripts\offline_rgbd_odometry_from_recording.py --session wrist_camera\recordings\session_20260703_104414 --odom-width 320 --odom-height 240 --status-every 10
```

The default backend is `opencv_pnp`, which matches visual features and uses depth to estimate a conservative translation trajectory. It is a stable first offline validation path, not full 6-DoF SLAM. Dense Open3D odometry is still available with `--backend open3d`, but it can be scene- and dependency-sensitive.

Save an overlay preview video:

```powershell
python wrist_camera\scripts\offline_rgbd_odometry_from_recording.py --session wrist_camera\recordings\session_20260703_104414 --odom-width 320 --odom-height 240 --save-preview --status-every 10
```

Process fewer frames for a quick smoke test:

```powershell
python wrist_camera\scripts\offline_rgbd_odometry_from_recording.py --session wrist_camera\recordings\session_20260703_104414 --max-frames 90 --odom-width 320 --odom-height 240 --status-every 10
```

Outputs are written by default to:

```text
wrist_camera\captures\offline_pose_outputs\SESSION_NAME\
  trajectory.csv
  poses.npy
  summary.json
  offline_odometry_info.json
  odometry_preview.mp4     # only with --save-preview
```

Without `--optimize-return-loop`, this is frame-to-frame visual odometry and
will accumulate drift. Use the loop option only when the recording is a known
move-and-return test; arbitrary task trajectories require general loop
detection or another pose source.

## Basic Offline RGB-D SLAM Baseline

Run the first keyframe/map baseline on a saved recording:

```powershell
python wrist_camera\scripts\offline_rgbd_basic_slam_from_recording.py --session wrist_camera\recordings\session_20260703_104414 --max-frames 90 --odom-width 320 --odom-height 240 --status-every 10
```

This writes:

```text
wrist_camera\captures\basic_slam_outputs\SESSION_NAME\
  trajectory.csv
  poses.npy
  keyframes.csv
  loop_candidates.csv
  sparse_map_points.ply
  slam_summary.json
```

This is still a baseline, not full ORB-SLAM3/RTAB-Map. It adds SLAM-style structure around the tracker: keyframes, sparse map points, and loop-candidate diagnostics. Loop candidates are reported but not yet used for pose-graph optimization.

Visualize an offline pose track after processing:

```powershell
python wrist_camera\scripts\visualize_offline_pose_trajectory.py --input wrist_camera\captures\offline_pose_outputs\session_20260703_104414
```

Create an interactive 3D animation with play/pause and a frame slider:

```powershell
python wrist_camera\scripts\visualize_offline_pose_3d_animation.py --input wrist_camera\captures\offline_pose_outputs\session_20260703_104414
```

This writes:

```text
wrist_camera\captures\offline_pose_outputs\SESSION_NAME\
  trajectory_overview.html
  trajectory_3d_animation.html
  trajectory_overview.summary.json
```

The overview report shows XY/XZ/YZ projections, translation over time, and feature/inlier diagnostics. The 3D animation shows the full path, played path, current pose marker, and camera axes.

## Notes

- The D405 gives RGB, depth, and intrinsics directly.
- DexUMI-style wrist pose still needs marker tracking, visual odometry, SLAM, or another pose source.
- Keep raw camera captures in `wrist_camera\captures\` and calibration files in `wrist_camera\calibration\`.
