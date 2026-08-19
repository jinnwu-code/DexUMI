# D405 camera-only live trace and HTML output

This README describes the Intel RealSense D405-only motion-trace setup in this repository. It is for the workflow where the D405 camera is the only tracking device: it records RGB-D video, estimates the camera/hand XYZ path from visual odometry, shows a live low-resolution trace while moving, and generates interactive HTML trajectory files afterward.

This was a useful intermediate setup. We roughly calibrated the D405-to-hand coordinate frame and verified that the XYZ directions behave correctly enough for visualization:

- `+X` = hand moves left
- `+Y` = hand moves forward
- `+Z` = hand moves down

Important caveat: D405-only tracking is not currently considered the final wrist-pose source. The XYZ trace is useful and visually meaningful, but large rotations can still cause visual-odometry drift or apparent sway because the D405 is estimating motion from RGB-D scene changes. For accurate wrist angles, the later iPhone/Record3D path is preferred.

## Hardware

Required:

- Intel RealSense D405 camera
- USB cable connected directly to the computer
- A well-lit, textured scene
- Objects/walls/surfaces roughly 15-40 cm from the D405

Avoid:

- blank white walls
- shiny/transparent objects as the only visible scene geometry
- very fast motion
- blocking the camera lens
- running Intel RealSense Viewer or RTAB-Map at the same time as this script

## Software environment

The scripts are intended to run from the existing `jinn-dexumi` Python environment:

```powershell
C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe
```

The launcher checks the important packages before recording:

- `numpy`
- `cv2` / OpenCV
- `pyrealsense2`

You usually do not need to activate conda manually. The PowerShell launcher calls the correct Python executable directly.

## Quick start

Open PowerShell and go to the repository root:

```powershell
cd "C:\Users\weiyu\Box\MINIMAX Lab\Undergraduate Resources\2_Student Work\1_Undergraduate\Weiyu Lin\Jinn_DexUMI"
```

Run the D405-only motion test:

```powershell
.\start_d405_motion_test.ps1
```

The script will:

1. Check the Python environment.
2. Check that the D405 is connected.
3. Ask you to press Enter before starting.
4. Start recording at `640x480`.
5. Use `60 Hz` capture settings when the camera supports it.
6. Open a preview window.
7. Show a lower-resolution live trace while you move.
8. Save the raw camera recording.
9. Run offline RGB-D odometry after recording stops.
10. Generate interactive HTML trajectory files.

There is no fixed 30-second limit in the current launcher. Record as long as needed, then stop when your movement is complete.

## How to perform a good test

Before pressing Enter:

1. Hold the D405/hand in the starting pose.
2. Point the D405 at textured, non-moving surfaces.
3. Keep the useful scene about 15-40 cm from the camera.

After pressing Enter:

1. Hold still for about 3 seconds.
2. Move slowly through the desired path.
3. Include simple XYZ movement first:
   - left/right
   - forward/back
   - up/down
4. Avoid huge fast rotations during a basic XYZ validation.
5. Return near the starting position if you want to check drift.
6. Stop the run when done.

To stop:

- Press `q` while the preview window is selected, or
- Close the preview window, or
- Press `Ctrl+C` once in PowerShell.

After stopping, do not immediately close PowerShell. Let it finish generating the HTML files.

## Output locations

Each run creates a timestamped session folder under:

```text
wrist_camera\recordings\
```

Example:

```text
wrist_camera\recordings\d405_motion_capture_20260714_165547
```

The raw recording contains files like:

```text
videos\observation.images.wrist\chunk-000\file-000.mp4
data\chunk-000\file-000.parquet
sidecars\camera\frames.parquet
```

The offline trajectory output is saved under:

```text
wrist_camera\captures\offline_pose_outputs\
```

For a stopped/manual run, the output folder often ends in:

```text
_open3d_partial
```

For a complete loop-style run, it may end in:

```text
_open3d_loop
```

Inside the offline output folder, the main camera-frame files are:

```text
trajectory.csv
poses.npy
summary.json
trajectory_overview.html
trajectory_3d_animation.html
```

If the provisional D405-to-hand calibration succeeds, there is also:

```text
hand_calibrated\trajectory.csv
hand_calibrated\trajectory_overview.html
hand_calibrated\trajectory_3d_animation.html
```

For most hand-path visualization, open:

```text
hand_calibrated\trajectory_3d_animation.html
```

That file uses the rough hand-coordinate calibration.

## What the calibration currently means

The current D405 calibration file is:

```text
wrist_camera\calibration\d405_to_hand_extrinsic.json
```

It stores a provisional D405-to-hand frame conversion. The current hand convention is:

```text
+X = left
+Y = forward
+Z = down
```

The current coordinate remap is:

```text
X_hand = -X_current
Y_hand =  Z_current
Z_hand =  Y_current
```

The file also includes an early SolidWorks angle estimate:

```text
roll X  = 13.00 deg
pitch Y = 14.01 deg
yaw Z   = 5.70 deg
```

The CAD translation/pivot offset is intentionally disabled in the D405-only path because it improved rotation centering in some tests but made the live XYZ trace worse. This is why `translation_m` is currently zero. A better pivot offset would need to be estimated from a dedicated pure-rotation calibration recording.

## What counts as a good result

A good D405-only XYZ test should show:

- no RealSense frame-number gap events
- video frames close to the number of camera rows
- stable capture timing close to the selected frame rate
- live trace moving in the same physical direction as the hand
- final HTML trace matching the rough path you moved

Direction check:

- moving the hand left should increase `X`
- moving the hand forward should increase `Y`
- moving the hand down should increase `Z`

This is the part we roughly verified: XYZ is working properly enough for visualization.

## Known limitations

D405-only odometry estimates camera motion from the visible RGB-D scene. It can drift when:

- the camera rotates a lot in place
- the scene is too blank
- the scene is too far away
- the camera moves too fast
- there are moving objects in view
- depth is noisy or missing

The most important limitation for the hand project is rotation. When the hand rotates around the wrist, D405-only tracking may interpret some of that as lateral translation. That is why the D405-only path is good for early camera-only trace visualization, but not the final preferred source for accurate wrist pose.

## Reprocessing an existing recording

If a recording already exists and you only want to regenerate the offline trajectory/HTML, run:

```powershell
& "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe" wrist_camera\scripts\run_d405_motion_pipeline.py --existing-session "wrist_camera\recordings\YOUR_SESSION_FOLDER"
```

Replace `YOUR_SESSION_FOLDER` with the actual session name, for example:

```powershell
& "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe" wrist_camera\scripts\run_d405_motion_pipeline.py --existing-session "wrist_camera\recordings\d405_motion_capture_20260714_165547"
```

## Troubleshooting

If PowerShell says conda is not recognized, do not worry. Use the launcher:

```powershell
.\start_d405_motion_test.ps1
```

or call Python directly:

```powershell
& "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe" wrist_camera\scripts\run_d405_motion_pipeline.py --device 335122270271 --width 640 --height 480 --fps 60 --duration-s 0
```

If the D405 is not found:

1. Unplug and reconnect the D405.
2. Close RealSense Viewer, RTAB-Map, or any other camera program.
3. Try a different USB port.
4. Run:

```powershell
& "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe" wrist_camera\scripts\record_raw_session.py --list
```

If the HTML looks wrong:

1. Check whether the scene had enough texture.
2. Repeat with slower motion.
3. Keep the scene closer to the D405, around 15-40 cm.
4. Test simple left/right, forward/back, and up/down movements separately.
5. Avoid judging wrist rotation accuracy from D405-only tracking.

