# Wrist Camera Pose Tracking Future Work

This note freezes the current RealSense D405 pose-tracking state so the project can temporarily move on to tactile sensing work without losing context.

## Current State

- The original DexUMI phone path used iPhone/Record3D, which provided RGB, depth, intrinsics, timestamps, and ARKit-style 6-DoF camera pose.
- The primary wrist observation camera is an Intel RealSense D405, replacing the OAK-1 W RGB `camera_0` role and adding auxiliary depth.
- The D405 gives RGB, depth, intrinsics, and timestamps, but a separate solution is still required to replace the iPhone/Record3D ARKit pose stream.
- The project now records synchronized D405 RGB/depth and encoder streams in a LeRobot-inspired folder layout.
- The current offline pose tools are:
  - `wrist_camera\scripts\offline_rgbd_odometry_from_recording.py`
  - `wrist_camera\scripts\offline_rgbd_basic_slam_from_recording.py`
  - `wrist_camera\scripts\visualize_offline_pose_trajectory.py`
  - `wrist_camera\scripts\visualize_offline_pose_3d_animation.py`

## Current Algorithms

### Offline RGB-D Odometry

The default backend in `offline_rgbd_odometry_from_recording.py` is `opencv_pnp`.

Despite the name, the current stable path is a conservative RGB-D feature tracker:

1. Detect ORB features in adjacent RGB frames.
2. Match descriptors between frames.
3. Use RealSense depth and intrinsics to back-project matched pixels to 3D.
4. Estimate robust frame-to-frame translation from matched 3D point pairs.
5. Accumulate frame-to-frame motion into a trajectory.

This is useful for validation, but it is not yet full 6-DoF SLAM.

### Basic RGB-D SLAM Baseline

`offline_rgbd_basic_slam_from_recording.py` adds SLAM-style structure around the tracker:

- keyframes
- sparse 3D map points
- loop-candidate diagnostics
- trajectory output
- 3D animation support

It does not yet do pose-graph optimization, bundle adjustment, relocalization, or dense mapping.

Smoke-test result on `session_20260703_104414`:

```text
processed_frames: 90
success_rate_excluding_first: 1.0
keyframes: 6
loop_candidates: 3
sparse_map_points: 471
failure_count: 0
```

## Main Concerns

### Missing IMU

The iPhone ARKit pipeline uses visual-inertial tracking. The D405-only path is vision/depth only, so it is more sensitive to:

- fast wrist motion
- motion blur
- low-texture scenes
- reflective surfaces
- hand/object occlusion
- repeated textures
- poor depth at the selected range
- camera exposure changes

### Current Motion Estimate Is Too Conservative

The stable tracker currently estimates mostly translation and keeps rotation near identity. This was intentional to avoid unstable native library crashes and to get a dependable first baseline.

Risk:

- wrist rotations may be underrepresented
- pose animation may look flatter than real camera motion
- accumulated trajectory may drift or compress real motion

### Scene Dependence

RGB-D-only tracking needs visible static structure in the camera view. A blank desk or a close-up hand filling the frame may produce weak feature matches.

Mitigation:

- add textured objects around the workspace
- avoid featureless/reflective surfaces
- keep some static background visible
- record deliberate SLAM validation motions before real manipulation tasks

### Depth Quality

D405 depth is strongest at close range, but the useful range still depends on surface texture, reflectivity, and angle.

Possible problems:

- invalid depth at feature points
- noisy depth around object edges
- depth mismatch between RGB and depth
- depth scale or alignment assumptions causing wrong 3D points

### Loop Candidates Are Not Yet Corrections

The basic SLAM script reports loop candidates, but it does not use them to correct drift.

Current status:

```text
loop_candidates.csv = diagnostic only
```

Future need:

```text
loop candidates -> pose graph edges -> optimize trajectory
```

### No Ground Truth Yet

There is no independent ground-truth wrist/camera pose source yet.

This makes it hard to know whether a trajectory is physically correct versus merely smooth.

Potential ground-truth options:

- ArUco/AprilTag board in the scene
- motion capture
- SteamVR tracker
- manually measured short motion
- fixed camera observing the wrist camera body

## Recommended Future Improvements

### 1. Better Validation Recording

Record a dedicated SLAM validation session before using real task data.

Suggested motion:

```text
10-20 seconds
slow left-right translation
slow forward-back translation
small rotations
textured background visible
avoid hand fully blocking the camera
```

Goal:

```text
Verify whether D405 RGB-D alone can recover a believable wrist-camera trajectory.
```

### 2. Add Rotation Estimation

Upgrade the stable tracker from translation-only to rigid 6-DoF estimation.

Possible approaches:

- 3D-3D RANSAC using matched RGB-D feature points
- PnP RANSAC using previous-frame 3D points and current-frame 2D keypoints
- OpenCV `solvePnPRansac`
- Open3D RGB-D odometry when stable on the target recordings

### 3. Pose Graph Optimization

Use keyframes and loop candidates to reduce drift.

Future pipeline:

```text
keyframes
local odometry edges
loop candidate edges
pose graph optimization
corrected trajectory
```

Useful libraries:

- Open3D pose graph tools
- g2o
- GTSAM
- RTAB-Map

### 4. Try RTAB-Map RGB-D

RTAB-Map is a strong candidate for a practical RGB-D SLAM backend.

Why it is relevant:

- supports RGB-D SLAM
- has loop closure
- can run offline
- widely used in robotics

Concerns:

- installation/setup complexity on Windows
- data format conversion from the current recording layout
- parameter tuning for close-range wrist-mounted D405 motion

### 5. Try ORB-SLAM3 RGB-D

ORB-SLAM3 is another possible backend.

Why it is relevant:

- stronger SLAM structure than the current simple tracker
- RGB-D mode exists
- common academic baseline

Concerns:

- Windows setup may be painful
- likely easier under WSL/Linux
- may need careful camera calibration and vocabulary files

### 6. Marker-Assisted Pose

If marker-free SLAM is unreliable, add a marker board.

Options:

- ArUco board
- AprilTag grid
- ChArUco board

Benefits:

- gives strong external pose reference
- easier debugging
- can validate RGB-D SLAM drift

Tradeoff:

- adds scene setup requirements
- may not match fully unconstrained use

### 7. Store Pose Confidence

Future dataset exports should not only store pose, but also confidence/quality fields.

Useful fields:

- number of feature matches
- number of valid 3D points
- inlier count
- odometry success flag
- keyframe id
- loop candidate count
- estimated pose source

This lets training or analysis code ignore low-confidence pose sections.

### 8. Compare Against Encoder Motion

The encoder stream can provide indirect validation.

Useful checks:

- pose changes should align in time with hand/wrist movement
- static periods should have low pose velocity
- large encoder motion with no visual pose change may indicate camera occlusion or tracker failure

### 9. Improve Visualization

Current visualization:

- HTML/SVG overview
- Plotly 3D trajectory animation

Future visualization:

- show keyframes and loop candidates in 3D
- overlay sparse map points
- color trajectory by tracking confidence
- side-by-side RGB frame and 3D pose playback
- export short MP4 summaries for lab updates

## Useful Commands

Run basic SLAM baseline:

```powershell
python wrist_camera\scripts\offline_rgbd_basic_slam_from_recording.py --session wrist_camera\recordings\session_20260703_104414 --max-frames 90 --odom-width 320 --odom-height 240 --status-every 10
```

Visualize basic SLAM trajectory:

```powershell
python wrist_camera\scripts\visualize_offline_pose_3d_animation.py --input wrist_camera\captures\basic_slam_outputs\session_20260703_104414 --title "Basic RGB-D SLAM Baseline"
```

Open:

```text
wrist_camera\captures\basic_slam_outputs\session_20260703_104414\trajectory_3d_animation.html
```

Run dependency check:

```powershell
python check_dependencies.py --include-camera --matplotlib-smoke
```

## Recommended Pause Point

It is reasonable to pause pose tracking here and move to Paxini/tactile sensor work.

Before returning to pose tracking, the best next action is:

```text
Record a deliberate SLAM validation session with textured scene content and known camera motion.
```

Then run:

```text
raw recording -> basic SLAM baseline -> 3D animation -> inspect failure modes
```

That result should decide whether to improve the in-repo baseline, add marker assistance, or integrate RTAB-Map/ORB-SLAM3.
