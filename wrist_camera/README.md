# Wrist Camera

This folder contains the RealSense D405 primary wrist-observation work. In the original DexUMI architecture, this is the OAK-1 W `camera_0` role used for demonstration video and policy input. D405 depth is retained as an auxiliary stream; the camera does not provide the iPhone/Record3D ARKit 6-DoF wrist pose.

## Current Scripts

- `scripts/realsense_d405_camera.py`: RGB-D capture, intrinsics, optional ArUco pose.
- `scripts/d405_object_locator.py`: optional diagnostic for click-to-localize a target surface point in metric D405 camera coordinates.
- `scripts/record_raw_session.py`: raw data collection for D405 RGB-D, timestamps, and optional encoder stream.
- `scripts/replay_recording_gui.py`: offline multi-panel replay of RGB, depth, and scaled encoder values.
- `scripts/realsense_rgbd_odometry.py`: marker-free RGB-D camera trajectory and guided move-and-return calibration.
- `scripts/d405_aruco_cube_tracker.py`: guided ArUco-cube calibration and live D405 6-DoF wrist-pose tracking.
- `scripts/iphone_record3d_pose_probe.py`: first-stage Record3D USB device and ARKit pose-stream test for reproducing DexUMI's iPhone tracker.

## Current Recording Status

The 2026-07-03 three-run stability test passed: RGB, depth, MP4, and frame-table counts matched; no RealSense frame gaps were detected; and encoder-camera p95 timestamp alignment was 16 ms.

See `recording_validation.md` for the validation log and next test criteria.

## Marker-Free D405 Trajectory Calibration (Primary Pose Path)

This is the current Option 2 workflow. It tracks the D405 itself from RGB and
depth changes in the stationary environment. It does not detect an object and
does not require the ArUco cube.

From the repository root, the recommended guided recording and full offline
6-DoF validation is:

```powershell
.\start_d405_motion_test.ps1
```

The launcher records every RGB-D frame first, checks for dropped frames, runs
dense Open3D odometry, measures the returned start/end pose directly, and uses
that return constraint to optimize the complete pose graph. It then creates an
interactive trajectory overview and animated 3D camera-orientation trace. The
uncorrected frame-to-frame result is retained under `raw_frame_to_frame` beside
the final loop-corrected trajectory.

The older live calibration command is still available for quick diagnostics:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --calibration-run
```

The preview automatically walks through three phases:

1. Hold the D405 still for the initial five-second countdown.
2. Move it slowly through a useful 3D path and return it to the starting pose
   before the 20-second countdown ends.
3. Hold it still at the starting pose for the final five seconds.

Each run is saved in a new timestamped folder under
`wrist_camera\captures\rgbd_odometry_output\calibration_*`. The folder contains
`trajectory.csv` with XYZ, quaternion, and 4x4 poses; `poses.npy`; and
`summary.json` with tracking success and return-to-start closure drift.

The first tracked pose is the origin. The environment still needs visible,
stationary texture or depth geometry; a blank featureless wall cannot provide
observable camera motion. Move slowly during this first calibration because
the CPU tracker runs below the D405's camera frame rate.

## Basic Commands

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --list
python wrist_camera\scripts\realsense_d405_camera.py --frames 300 --preview --output-dir wrist_camera\captures\camera_test_output
python wrist_camera\scripts\record_raw_session.py --duration-s 30 --frames 999999 --preview --preview-every 3 --diagnostics --video-queue-size 240 --depth-queue-size 64 --depth-writer-threads 8 --encoder-port COM7 --encoder-baud 230400 --task "test grasp motion"
python wrist_camera\scripts\replay_recording_gui.py
```

More commands are listed in `scripts\COMMANDS.md`.

## Phase 1 ArUco Cube Wrist Tracking

The D405 uses its factory camera intrinsics. The cube tracker separately learns
the rigid geometry between the markers on an already assembled cube, so it does
not require a hard-coded cube net. Measure the black square of one marker (not
the surrounding white paper) and pass that side length in metres.

If the cube's dictionary or IDs are unknown, identify them first:

```powershell
python wrist_camera\scripts\d405_aruco_cube_tracker.py --scan-tags
```

Hold each face nearly square to the camera and write down the reported IDs. A
common older 3D-printed cube uses `DICT_ARUCO_ORIGINAL`, not `DICT_4X4_50`.

Calibrate a cube carrying `DICT_4X4_50` markers 0 through 5 with 30 mm black
squares:

```powershell
python wrist_camera\scripts\d405_aruco_cube_tracker.py --calibrate-cube --marker-ids 0,1,2,3,4,5 --marker-length-m 0.030
```

Slowly show pairs of neighboring faces together. The cube may be moved during
this geometry-calibration step. Press `S` after all six IDs report as connected.
The calibration is saved to `wrist_camera\calibration\aruco_cube.json`.

Then fix the cube rigidly in the workspace and track the wrist camera:

```powershell
python wrist_camera\scripts\d405_aruco_cube_tracker.py --track
```

Press `Z` once at the desired starting pose to create a relative zero, move the
camera/hand slowly, and press `Q` to save. Tracking outputs are written under
`wrist_camera\captures\aruco_cube_tracking\track_*\wrist_pose.csv`.

## Optional Original DexUMI iPhone Pose Path

DexUMI used Record3D to stream an iPhone's ARKit 6-DoF camera pose. The D405
remains the primary wrist RGB observation camera; the rigidly mounted iPhone is
the tracking source. On Windows, install the Apple/iTunes mobile-device USB
driver, install Record3D on the phone, enable its paid USB Streaming Mode, and
trust the computer.

Install the optional Python binding:

```powershell
python -m pip install record3d==1.4.1
```

List the phone after Record3D USB streaming has been started:

```powershell
python wrist_camera\scripts\iphone_record3d_pose_probe.py --list
```

Then record a short pose-only test:

```powershell
python wrist_camera\scripts\iphone_record3d_pose_probe.py --duration-s 20 --preview
```

See `notes.md` for the design notes comparing the original phone setup and the D405 replacement.

See `pose_tracking_future_work.md` for the current SLAM/pose-tracking concerns, limitations, and future improvement paths.

## Primary DexUMI Camera Workflow

The primary output is the unmodified RGB video stored at `videos/observation.images.wrist/...`. With preview enabled, a guide reminds the operator to keep the hand, fingertips, task object, and contact region visible. That guide is never written into the training video.

The recorder discards 30 warm-up frames by default before starting session timestamps and video capture. Use `--warmup-frames N` to change this or `--no-framing-guide` to hide the preview guide.

## Optional Object Point Diagnostic

The interactive locator is not part of the original OAK camera role. It aligns depth to RGB and lets you click a visible object to estimate a selected surface point in the D405 optical frame:

```text
+X = image right
+Y = image down
+Z = forward from the camera
```

The saved JSONL includes the clicked pixel, median patch depth, metric XYZ, timestamps, and valid-depth count. This is a selected 3D surface point, not yet automatic object recognition, full object pose, or a robot/world-frame grasp target.
