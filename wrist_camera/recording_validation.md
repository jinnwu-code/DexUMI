# Wrist Camera Recording Validation

This log tracks whether the D405 + encoder recorder is stable enough to use for real data collection.

## 2026-07-13: Primary Wrist Observation Validation

The recorder was realigned with the original DexUMI camera architecture:

- D405 RGB is the primary wrist observation and OAK-1 W `camera_0` equivalent.
- D405 depth is an auxiliary sidecar.
- D405 does not claim to provide the iPhone/Record3D 6-DoF wrist pose.
- 30 warm-up frames and all first-frame metadata I/O occur before recording begins.

Final continuity-check session:

```text
wrist_camera/recordings/session_20260713_164150
```

Results:

- 84 data rows, 84 camera rows, and 84 RGB video frames
- zero RealSense frame-number gap events
- zero video-writer and depth-writer drops
- RealSense timestamp interval: 33.34 ms mean, 33.58 ms p95
- encoder-camera nearest-sample absolute delta: 6.90 ms mean, 16.00 ms p95
- steady capture-loop time: 32.72 ms mean, 33.69 ms p95

The previous startup discontinuity was traced to first-frame metadata I/O between frames 0 and 1. Moving initialization before the recording boundary removed it.

## 2026-07-13: Current Hardware Integration Smoke Test

Connected hardware:

- Intel RealSense D405 serial `335122270271`, firmware `5.12.14.100`
- Calibrated encoder controller on `COM7` at `230400` baud

Session:

```text
wrist_camera/recordings/session_20260713_162238
```

Results:

- 106 main data rows, 106 camera rows, and 106 RGB video frames
- RGB video opened successfully at 30 FPS
- no video-writer or depth-writer drops
- encoder-camera nearest-sample absolute delta: 6.40 ms mean, 16.00 ms p95
- one startup RealSense frame-number jump (`+5`), with all other increments equal to one
- one 785 ms startup camera wait; steady-state p95 loop time was 33.66 ms

Interpretation:

- Current D405 RGB/depth plus calibrated encoder recording works end to end.
- The single startup discontinuity should be treated as warm-up behavior and checked again on the first real manipulation recording.

The interactive target-point locator also passed a 30-frame live test and produced metric XYZ measurements in the aligned D405 optical frame. See `scripts/d405_object_locator.py`.

## 2026-07-03: Three 30 s Stability Runs

Command family:

```powershell
python wrist_camera\scripts\record_raw_session.py --duration-s 30 --frames 999999 --preview --preview-every 3 --diagnostics --video-queue-size 240 --depth-queue-size 64 --depth-writer-threads 8 --encoder-port COM7 --encoder-baud 230400 --task "validation recording N"
```

Recorder output format:

- Main frame table: `data/chunk-000/file-000.parquet`
- Wrist RGB video: `videos/observation.images.wrist/chunk-000/file-000.mp4`
- Camera timing sidecars: `sidecars/camera/frames.parquet` and `sidecars/camera/timing.parquet`
- Depth sidecars: `sidecars/camera/depth_chunks/depth_chunk_*.npz`
- Encoder sidecar: `sidecars/encoder/encoder.parquet`

Results:

| Session | Data rows | RGB sidecar frames | Depth frames | MP4 frames | RealSense frame gaps | RealSense dt mean | Encoder-camera p95 |
|---|---:|---:|---:|---:|---:|---:|---:|
| `session_20260703_103058` | 874 | 874 | 874 | 874 | 0 | 33.30 ms | 16.00 ms |
| `session_20260703_103025` | 872 | 872 | 872 | 872 | 0 | 33.30 ms | 16.00 ms |
| `session_20260703_102952` | 872 | 872 | 872 | 872 | 0 | 33.30 ms | 16.00 ms |

Loop timing after excluding frame 0 startup/warmup:

| Session | Loop mean | Loop p95 | Loop max | Camera wait max |
|---|---:|---:|---:|---:|
| `session_20260703_103058` | 33.24 ms | 48.03 ms | 51.71 ms | 36.03 ms |
| `session_20260703_103025` | 33.23 ms | 48.40 ms | 50.84 ms | 35.52 ms |
| `session_20260703_102952` | 33.23 ms | 48.62 ms | 52.80 ms | 37.74 ms |

Conclusion:

- The camera stream is stable at about 30 Hz.
- RGB video, RGB frame sidecar, depth sidecar, and main frame table counts match for all three runs.
- No RealSense color frame gaps were detected.
- Encoder-camera timestamp alignment is good for this stage, with p95 absolute delta at 16 ms.
- The large loop-time spike seen in each run occurred only on frame 0 and is treated as RealSense startup/warmup, not steady-state capture lag.

## Next Validation

The next validation should be a real short manipulation recording rather than another idle stability test.

Goal:

- Prove that the current recorder captures useful synchronized training observations while the hardware is actually moving.

Suggested procedure:

1. Mount the D405 approximately where it will be on the wrist.
2. Start the scaled encoder monitor first and confirm all six channels move in the correct direction.
3. Record a 30-60 s task episode with visible hand/object motion.
4. Move each joint at least once and include one simple object interaction if possible.
5. Inspect the session for dropped frames, timestamp alignment, and reasonable encoder state changes.

Pass criteria:

- RGB/depth/video/main table frame counts still match.
- RealSense frame gaps remain `0`.
- Encoder-camera p95 absolute timestamp delta stays near one camera frame period or better, ideally `<= 20 ms`.
- `observation.state` values change when the hand moves and remain within the calibrated `0..1000` range.
- The RGB video is visually usable: no obvious freezes, severe blur, or long preview stalls.

## Calibration Range Review

The validation recordings include both scaled encoder values and raw encoder values. The raw values can be reused to refine the `0..1000` calibration when a channel saturates at either endpoint.

Scanned sessions:

- `session_20260702_181745`
- `session_20260702_182606`
- `session_20260702_184406`
- `session_20260703_102952`
- `session_20260703_103025`
- `session_20260703_103058`
- `session_20260703_104106`
- `session_20260703_104414`

Comparison against `joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json`:

| Channel | Current calibration raw min..max | Widest observed raw min..max | Below old min | Above old max | Current span | Observed span | Suggested raw min..max with 2% margin |
|---|---:|---:|---:|---:|---:|---:|---:|
| CH0 | `1783891..2494191` | `1574542..2512654` | 209349 | 18463 | 710300 | 938112 | `1555780..2531416` |
| CH1 | `2740784..3936176` | `2820321..4324155` | 0 | 387979 | 1195392 | 1503834 | `2790244..4354232` |
| CH2 | `4195065..5439131` | `3785991..5751380` | 409074 | 312249 | 1244066 | 1965389 | `3746683..5790688` |
| CH3 | `4234024..5425452` | `4244117..5728171` | 0 | 302719 | 1191428 | 1484054 | `4214436..5757852` |
| CH4 | `4355947..5502157` | `4215703..5849276` | 140244 | 347119 | 1146210 | 1633573 | `4183032..5881947` |
| CH5 | `4237088..5435395` | `4157695..5813214` | 79393 | 377819 | 1198307 | 1655519 | `4124585..5846324` |

Interpretation:

- Endpoint saturation is expected with the current calibration because the validation recordings moved outside the original raw min/max ranges.
- CH2 has the largest lower-side mismatch.
- CH1, CH4, and CH5 have large upper-side mismatches.
- CH0 has a much lower observed minimum than the original calibration, which explains zero-end saturation if the channel is inverted.

Recommended next action:

- Create a revised calibration JSON using the suggested ranges above, keeping the same inversion settings.
- Treat the revised calibration as a candidate until one more replay/monitor check confirms each channel moves smoothly without spending excessive time pinned at `0` or `1000`.
