# DexUMI Camera Role Notes: OAK-1 W, iPhone/Record3D, and RealSense D405

## Architecture Correction

The original DexUMI system uses two camera roles. The wrist-mounted OAK-1 W is `camera_0`, the primary wide-angle RGB observation used for demonstrations, visual processing, and policy input. The iPhone/Record3D source is `camera_1`, providing RGB-D, intrinsics, and ARKit 6-DoF wrist pose for synchronization and action construction.

The D405 should first replace the OAK-1 W `camera_0` observation role while adding auxiliary aligned depth. It can reproduce much of the iPhone's RGB-D payload, but it does not replace the ARKit pose stream without a separate marker, SLAM, external-tracker, or robot-kinematics solution. Earlier sections below that compare D405 directly with the iPhone should be read as analysis of that secondary pose/depth gap, not as the primary camera-role definition.

## What the Original Phone Camera Does

The open-source DexUMI project uses an iPhone through Record3D. In the code, this is implemented by:

```text
external\DexUMI\dexumi\camera\iphone_camera.py
```

The iPhone path provides more than video. Each frame can include:

- RGB image.
- Depth image.
- Camera intrinsics matrix.
- A 4x4 camera pose matrix from ARKit/Record3D.
- Capture timestamp and receive timestamp.

The `IphoneCamera.get_camera_frame()` function pulls:

- `session.get_rgb_frame()`
- `session.get_depth_frame()`
- `session.get_intrinsic_mat()`
- `session.get_camera_pose()`

It converts the Record3D/ARKit quaternion and translation into a 4x4 homogeneous pose matrix and returns it in `FrameData.pose`.

## How DexUMI Uses That Data

The common camera frame container is:

```text
external\DexUMI\dexumi\camera\camera.py
```

`FrameData` contains:

- `rgb`
- `depth`
- `pose`
- `capture_time`
- `receive_time`
- `intrinsics`

During recording, `VideoRecorder` stores video frames as `camera_N.mp4` and stores numeric camera fields such as `pose`, `capture_time`, `receive_time`, and `intrinsics` into the episode zarr group.

During processing, `ExoDataBuffer` uses:

```text
camera_0
camera_1
numeric_0
```

The important convention is:

- `camera_0`: main exoskeleton visual stream.
- `camera_1`: tracking/replay stream with `pose`, `depth`, and `intrinsics`.
- `numeric_0`: encoder joint angles.

The processing code interpolates the tracking camera pose to the valid `camera_0` timestamps and saves:

```text
pose_interp
joint_angles_interp
valid_indices
replay_rgb
replay_depth
replay_intrinsic
```

## What RealSense D405 Can Replace Directly

DexUMI already has a RealSense camera wrapper:

```text
external\DexUMI\dexumi\camera\realsense_camera.py
```

The existing `RealSenseCamera` class can provide:

- RGB image.
- Depth image.
- Capture timestamp and receive timestamp.
- Optional depth-to-color alignment.

For a two-camera D405 setup, each D405 can be treated as a `Camera` source and recorded by `VideoRecorder`.

## What D405 Does Not Replace Automatically

The iPhone/Record3D path provides ARKit world pose through `get_camera_pose()`.

A RealSense D405 gives RGB/depth, but it does not directly give the same ARKit-style 6-DoF world pose trajectory in the current DexUMI code. Therefore, replacing the phone with D405 means you must decide how to provide `pose`:

1. Fixed-camera setup:
   - If the D405 cameras are rigidly mounted and do not move, use a fixed extrinsic transform for each camera.
   - This is enough for RGB/depth observation, but it is not the same as tracking wrist motion.

2. Marker-based pose tracking:
   - Add AprilTag/ArUco markers to the exoskeleton or wrist mount.
   - Use D405 RGB frames to estimate a 4x4 pose per frame.
   - Store that pose in `FrameData.pose` so the existing DexUMI processing path can keep working.

3. External tracker:
   - Use motion capture, OptiTrack, SteamVR tracker, or another 6-DoF tracking system.
   - Synchronize and store its pose as the `camera_1/pose` stream.

## Updated Project Assumption

Clarification: the RealSense D405 is intended to replace the original iPhone at the wrist/exoskeleton area, not just act as a fixed external observer.

This changes the pose-tracking strategy:

- If the D405 is rigidly mounted where the phone used to be, then estimating the D405 camera trajectory can replace the original iPhone/ARKit camera trajectory in principle.
- The missing piece is the tracking algorithm. The iPhone gets this from ARKit/Record3D. The D405 needs us to add visual odometry, RGB-D SLAM, marker tracking, or another pose estimator.
- The output we need is still the same DexUMI-style `FrameData.pose`: a 4x4 transform per frame, synchronized with RGB/depth and encoder timestamps.

## Recommended Direction for This Project

Because the D405 is replacing the wrist-mounted phone, the most practical path is:

1. Use the wrist-mounted D405 as the primary RGB-D camera stream.
2. Calibrate and save the D405 intrinsics.
3. Add a pose estimator for the moving D405:
   - Best first implementation: ArUco/AprilTag marker in the environment or on a rigid reference.
   - More advanced implementation: RGB-D visual odometry / SLAM such as RTAB-Map or ORB-SLAM3 RGB-D.
4. Store the estimated D405 pose as `FrameData.pose`.
4. Keep the DexUMI data schema compatible:
   - `camera_0`: wrist-mounted D405 RGB/depth.
   - `camera_1`: optional second D405 or tracking/reference stream.
   - `numeric_0`: encoder joint angles.

The first milestone should be simple: get stable RGB/depth/intrinsics from the wrist-mounted D405. The second milestone is to add pose.

## Near-Term Camera Tasks

- [ ] Confirm the wrist-mounted D405 is detected by serial number.
- [ ] Capture RGB and depth from the wrist-mounted D405.
- [ ] Save camera intrinsics for the D405.
- [ ] Save a short RGB-D test recording while moving the wrist/exoskeleton.
- [ ] Choose the first pose method: ArUco/AprilTag reference marker, RGB-D SLAM, or external tracker.
- [ ] Store the selected pose estimate as a 4x4 matrix per frame.
- [ ] Verify the pose is smooth and synchronized with encoder data.

## Test Script Added for This Project

This workspace includes a standalone D405 test script:

```text
wrist_camera\scripts\realsense_d405_camera.py
```

List connected RealSense cameras:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --list
```

Capture RGB-D frames from the first detected D405:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --frames 300 --preview --output-dir wrist_camera\captures\camera_test_output
```

Capture from a specific camera serial number:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --device YOUR_SERIAL --frames 300 --preview --output-dir wrist_camera\captures\camera_0_test
```

If an ArUco marker is added to the exoskeleton/wrist mount, estimate a 4x4 marker pose:

```powershell
python wrist_camera\scripts\realsense_d405_camera.py --aruco --marker-length-m 0.04 --frames 300 --preview --output-dir wrist_camera\captures\camera_aruco_test
```

This script mirrors the DexUMI `FrameData` concept by producing RGB, depth, intrinsics, timestamps, and optional pose. Without `--aruco`, `pose` is not available because D405 does not provide the ARKit-style pose that Record3D provides from the iPhone.

## RGB-D Visual Odometry Script

This workspace also includes a first-pass vision-only pose estimator:

```text
wrist_camera\scripts\realsense_rgbd_odometry.py
```

It uses the wrist-mounted D405 RGB-D stream and Open3D RGB-D odometry to estimate frame-to-frame camera motion, then accumulates a 4x4 pose trajectory.

Check/update dependencies if needed:

```powershell
conda env update -f environment.yml
python check_dependencies.py --include-camera --matplotlib-smoke
```

List cameras:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --list
```

Run live RGB-D odometry:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --frames 600 --preview --output-dir wrist_camera\captures\rgbd_odometry_output
```

Run on a specific D405 serial number:

```powershell
python wrist_camera\scripts\realsense_rgbd_odometry.py --device YOUR_SERIAL --frames 600 --preview --output-dir wrist_camera\captures\rgbd_odometry_output
```

Outputs:

- `trajectory.csv`: one pose per processed frame.
- `poses.npy`: stacked 4x4 pose matrices.
- `session_info.json`: run metadata and pose convention.

Important limitation: this is visual odometry, not full loop-closing SLAM. It can drift, especially with fast wrist motion, low texture, changing lighting, reflective objects, or poor depth. It is useful as the first test of whether the wrist-mounted D405 can generate a DexUMI-style pose stream before adopting a heavier backend like RTAB-Map or ORB-SLAM3.
