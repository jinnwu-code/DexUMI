# iPhone-only wrist pose tests

This folder is intentionally separate from `wrist_camera/`.

Goal:

- Use the iPhone/Record3D stream as the wrist pose source.
- Record both XYZ and rotation from the same tracker.
- Zero every run from the stillest short window near the beginning.
- Convert the result into the hand coordinate convention:
  - `+X = left`
  - `+Y = forward`
  - `+Z = down`

Run:

```powershell
.\start_iphone_wrist_pose_test.ps1
```

For XYZ-only tests where the output rotation is locked to zero:

```powershell
.\start_iphone_wrist_xyz_test.ps1
```

Output:

```text
iphone_wrist/recordings/<session>/
  raw_record3d_pose.csv
  trajectory.csv
  poses.npy
  summary.json
  trajectory_3d_animation.html
```

Recommended first tests:

1. Stillness test: hold still for 15-20 seconds.
   - Good: final XYZ close to zero if you return to the start, ideally under 1-2 cm.
   - Good: final rotation close to zero, ideally under 2-3 degrees.

2. Pure rotation test: rotate the wrist without intentionally translating.
   - Good: angles change a lot.
   - Good: XYZ does not explode or swirl meters away.

3. Axis tests:
   - Move left only: `x` should increase.
   - Move forward only: `y` should increase.
   - Move down only: `z` should increase.

For axis tests, prefer `start_iphone_wrist_xyz_test.ps1` so the HTML replay focuses only on the position trace.

If an axis is flipped or swapped, edit:

```text
iphone_wrist/calibration/iphone_to_hand_axes.json
```

Specifically edit `hand_axes_in_iphone_zeroed_frame`, then rerun the test.

## Wrist pivot offset calibration

Record3D tracks the iPhone camera/device origin, not the physical wrist pivot.
If the phone is mounted away from the wrist point, rotating around the wrist can
make the phone camera move in an arc. To report the wrist point instead of the
iPhone camera point, calibrate the lever-arm offset.

Recommended calibration:

1. Run the full pose test:

   ```powershell
   .\start_iphone_wrist_pose_test.ps1
   ```

2. Hold still for the first 1-2 seconds.
3. Rotate around the real wrist pivot as much as possible without translating the wrist.
4. Stop with `q`.
5. Estimate and write the wrist offset:

   ```powershell
   & "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe" iphone_wrist\scripts\estimate_iphone_wrist_pivot_offset.py --session iphone_wrist\recordings\<session_name> --write-calibration
   ```

This updates:

```text
iphone_wrist/calibration/iphone_to_hand_axes.json
```

The processing code then uses:

```text
wrist_position_in_iphone_zeroed_frame_m
```

to convert iPhone-camera pose into wrist-pivot pose.
