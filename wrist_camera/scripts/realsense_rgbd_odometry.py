#!/usr/bin/env python3
"""Live RGB-D visual odometry for a wrist-mounted RealSense D405.

This estimates a per-frame 4x4 camera pose trajectory from RealSense RGB-D
frames using Open3D's RGB-D odometry backend. It is a first-pass replacement
for the iPhone/Record3D pose stream used by DexUMI.
"""

from __future__ import annotations

import argparse
import csv
import json
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from project_runtime import conda_install_hint
from realsense_d405_camera import RealSenseD405Camera, list_devices


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Estimate D405 camera pose with RGB-D visual odometry."
    )
    parser.add_argument("--list", action="store_true", help="List RealSense devices.")
    parser.add_argument("--device", help="RealSense serial number to use.")
    parser.add_argument("--width", type=int, default=640, help="Color/depth width.")
    parser.add_argument("--height", type=int, default=480, help="Color/depth height.")
    parser.add_argument("--fps", type=int, default=30, help="Stream FPS.")
    parser.add_argument("--frames", type=int, default=600, help="Frames to process.")
    parser.add_argument(
        "--duration-s",
        type=float,
        default=0.0,
        help="Stop after this many tracking seconds. 0 uses --frames.",
    )
    parser.add_argument(
        "--warmup-frames",
        type=int,
        default=30,
        help="Discard this many RGB-D frames before establishing the origin.",
    )
    parser.add_argument(
        "--calibration-run",
        action="store_true",
        help=(
            "Run an automatic marker-free move-and-return validation: hold still, "
            "move and return, then hold still again."
        ),
    )
    parser.add_argument(
        "--settle-s",
        type=float,
        default=5.0,
        help="Initial stationary countdown for --calibration-run.",
    )
    parser.add_argument(
        "--motion-s",
        type=float,
        default=20.0,
        help="Time to move the camera and return for --calibration-run.",
    )
    parser.add_argument(
        "--final-hold-s",
        type=float,
        default=5.0,
        help="Stationary time after returning for --calibration-run.",
    )
    parser.add_argument(
        "--odom-width",
        type=int,
        default=320,
        help="Width used for Open3D odometry after downsampling. Use 0 for native width.",
    )
    parser.add_argument(
        "--odom-height",
        type=int,
        default=240,
        help="Height used for Open3D odometry after downsampling. Use 0 for native height.",
    )
    parser.add_argument(
        "--process-every",
        type=int,
        default=1,
        help="Run odometry every N camera frames. Larger values improve responsiveness.",
    )
    parser.add_argument(
        "--async-capture",
        action="store_true",
        help=(
            "Read RealSense frames in a background thread and process the newest "
            "available frame. This improves real-time behavior when odometry is slow."
        ),
    )
    parser.add_argument(
        "--queue-size",
        type=int,
        default=1,
        help="Frame queue size for --async-capture. 1 keeps only the newest frame.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("wrist_camera/captures/rgbd_odometry_output"),
        help="Directory for trajectory output.",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Show RGB preview with odometry status. Press q to quit.",
    )
    parser.add_argument(
        "--max-depth-m",
        type=float,
        default=1.0,
        help="Ignore depth farther than this value. D405 is best at close range.",
    )
    parser.add_argument(
        "--method",
        choices=["hybrid", "color", "depth"],
        default="hybrid",
        help="Open3D odometry term.",
    )
    parser.add_argument(
        "--max-step-m",
        type=float,
        default=0.08,
        help=(
            "Reject a single frame-to-frame solution translating farther than "
            "this many metres. Prevents catastrophic false jumps."
        ),
    )
    parser.add_argument(
        "--max-step-deg",
        type=float,
        default=25.0,
        help=(
            "Reject a single frame-to-frame solution rotating farther than this "
            "many degrees. Move slowly enough to remain below this limit."
        ),
    )
    parser.add_argument(
        "--save-every",
        type=int,
        default=0,
        help="Save debug RGB frames every N frames. Use 0 to disable.",
    )
    parser.add_argument(
        "--status-every",
        type=int,
        default=10,
        help="Print one status line every N processed odometry frames. Use 1 for every frame.",
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Suppress per-frame status prints.",
    )
    return parser.parse_args()


def require_modules():
    try:
        import cv2
        import open3d as o3d
        import pyrealsense2 as rs
    except ImportError as exc:
        raise SystemExit(
            "Missing RGB-D odometry dependencies. "
            f"Import error: {exc}. "
            f"{conda_install_hint('pyrealsense2', 'opencv-contrib-python', 'open3d')}"
        ) from exc
    return cv2, o3d, rs


def make_o3d_intrinsic(o3d, camera_matrix: np.ndarray, width: int, height: int):
    return o3d.camera.PinholeCameraIntrinsic(
        width,
        height,
        float(camera_matrix[0, 0]),
        float(camera_matrix[1, 1]),
        float(camera_matrix[0, 2]),
        float(camera_matrix[1, 2]),
    )


def make_rgbd_image(o3d, cv2, rgb_bgr, depth_raw, depth_scale_m, max_depth_m):
    rgb_rgb = cv2.cvtColor(rgb_bgr, cv2.COLOR_BGR2RGB)
    color = o3d.geometry.Image(rgb_rgb)
    depth = o3d.geometry.Image(depth_raw)

    # Open3D uses depth_m = raw_depth / depth_scale.
    # RealSense uses depth_m = raw_depth * depth_scale_m.
    depth_scale_for_open3d = 1.0 / float(depth_scale_m)

    return o3d.geometry.RGBDImage.create_from_color_and_depth(
        color,
        depth,
        depth_scale=depth_scale_for_open3d,
        depth_trunc=max_depth_m,
        convert_rgb_to_intensity=False,
    )


def prepare_odometry_inputs(
    cv2,
    rgb_bgr: np.ndarray,
    depth_raw: np.ndarray,
    camera_matrix: np.ndarray,
    odom_width: int,
    odom_height: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, int, int]:
    native_height, native_width = depth_raw.shape[:2]
    target_width = odom_width if odom_width > 0 else native_width
    target_height = odom_height if odom_height > 0 else native_height

    if target_width == native_width and target_height == native_height:
        return rgb_bgr, depth_raw, camera_matrix, native_width, native_height

    rgb_small = cv2.resize(
        rgb_bgr, (target_width, target_height), interpolation=cv2.INTER_AREA
    )
    depth_small = cv2.resize(
        depth_raw, (target_width, target_height), interpolation=cv2.INTER_NEAREST
    )

    scale_x = target_width / native_width
    scale_y = target_height / native_height
    scaled_intrinsics = camera_matrix.copy()
    scaled_intrinsics[0, 0] *= scale_x
    scaled_intrinsics[1, 1] *= scale_y
    scaled_intrinsics[0, 2] *= scale_x
    scaled_intrinsics[1, 2] *= scale_y

    return rgb_small, depth_small, scaled_intrinsics, target_width, target_height


def make_jacobian(o3d, method: str):
    if method == "hybrid":
        return o3d.pipelines.odometry.RGBDOdometryJacobianFromHybridTerm()
    if method == "color":
        return o3d.pipelines.odometry.RGBDOdometryJacobianFromColorTerm()
    return o3d.pipelines.odometry.RGBDOdometryJacobianFromDepthTerm()


def flatten_pose(pose: np.ndarray) -> list[float]:
    return [float(value) for value in pose.reshape(-1)]


def pose_to_quaternion_wxyz(pose: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a pose rotation matrix to a normalized quaternion (w, x, y, z)."""
    r = pose[:3, :3]
    trace = float(np.trace(r))
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(r)))
        if i == 0:
            s = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) * 2.0
            w = (r[2, 1] - r[1, 2]) / s
            x = 0.25 * s
            y = (r[0, 1] + r[1, 0]) / s
            z = (r[0, 2] + r[2, 0]) / s
        elif i == 1:
            s = np.sqrt(max(0.0, 1.0 + r[1, 1] - r[0, 0] - r[2, 2])) * 2.0
            w = (r[0, 2] - r[2, 0]) / s
            x = (r[0, 1] + r[1, 0]) / s
            y = 0.25 * s
            z = (r[1, 2] + r[2, 1]) / s
        else:
            s = np.sqrt(max(0.0, 1.0 + r[2, 2] - r[0, 0] - r[1, 1])) * 2.0
            w = (r[1, 0] - r[0, 1]) / s
            x = (r[0, 2] + r[2, 0]) / s
            y = (r[1, 2] + r[2, 1]) / s
            z = 0.25 * s
    quaternion = np.asarray([w, x, y, z], dtype=np.float64)
    norm = float(np.sqrt(np.sum(quaternion * quaternion)))
    if norm <= 1e-12:
        return 1.0, 0.0, 0.0, 0.0
    quaternion /= norm
    return tuple(float(value) for value in quaternion)


def rotation_angle_deg(pose: np.ndarray) -> float:
    cosine = (float(np.trace(pose[:3, :3])) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def calibration_phase(elapsed_s: float, args: argparse.Namespace) -> tuple[str, float]:
    if elapsed_s < args.settle_s:
        return "initial_hold", args.settle_s - elapsed_s
    elapsed_s -= args.settle_s
    if elapsed_s < args.motion_s:
        return "move_and_return", args.motion_s - elapsed_s
    elapsed_s -= args.motion_s
    if elapsed_s < args.final_hold_s:
        return "final_hold", args.final_hold_s - elapsed_s
    return "complete", 0.0


def calibration_prompt(phase: str) -> str:
    return {
        "initial_hold": "HOLD CAMERA STILL - establishing start",
        "move_and_return": "MOVE SLOWLY - return to start before countdown ends",
        "final_hold": "HOLD STILL AT START POSITION",
        "complete": "CALIBRATION COMPLETE",
        "tracking": "MARKER-FREE RGB-D TRACKING",
    }[phase]


class LatestFrameReader:
    def __init__(self, camera: RealSenseD405Camera, queue_size: int = 1) -> None:
        self.camera = camera
        self.frames: queue.Queue = queue.Queue(maxsize=max(1, queue_size))
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.captured_count = 0
        self.dropped_count = 0
        self.error: BaseException | None = None

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        self.thread.join(timeout=2.0)

    def get(self, timeout: float = 2.0):
        if self.error is not None:
            raise self.error
        try:
            return self.frames.get(timeout=timeout)
        except queue.Empty as exc:
            if self.error is not None:
                raise self.error from exc
            raise TimeoutError("Timed out waiting for a RealSense frame.") from exc

    def _run(self) -> None:
        try:
            while not self.stop_event.is_set():
                frame = self.camera.get_frame()
                self.captured_count += 1
                if self.frames.full():
                    try:
                        self.frames.get_nowait()
                        self.dropped_count += 1
                    except queue.Empty:
                        pass
                self.frames.put_nowait(frame)
        except BaseException as exc:
            self.error = exc
            self.stop_event.set()


def save_trajectory(output_dir: Path, rows: list[dict], poses: list[np.ndarray]) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)

    csv_path = output_dir / "trajectory.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(
            [
                "processed_index",
                "frame_index",
                "timestamp_s",
                "capture_time",
                "receive_time",
                "phase",
                "success",
                "step_translation_m",
                "step_rotation_deg",
                "tx_m",
                "ty_m",
                "tz_m",
                "qw",
                "qx",
                "qy",
                "qz",
                *[f"pose_{i}" for i in range(16)],
            ]
        )
        for row, pose in zip(rows, poses):
            qw, qx, qy, qz = pose_to_quaternion_wxyz(pose)
            writer.writerow(
                [
                    row["processed_index"],
                    row["frame_index"],
                    row["timestamp_s"],
                    row["capture_time"],
                    row["receive_time"],
                    row["phase"],
                    row["success"],
                    row["step_translation_m"],
                    row["step_rotation_deg"],
                    pose[0, 3],
                    pose[1, 3],
                    pose[2, 3],
                    qw,
                    qx,
                    qy,
                    qz,
                    *flatten_pose(pose),
                ]
            )

    np.save(output_dir / "poses.npy", np.stack(poses, axis=0))


def write_session_info(
    output_dir: Path, args: argparse.Namespace, serials: list[str], device_serial: str
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    info = {
        "args": vars(args),
        "detected_serials": serials,
        "device_serial": device_serial,
        "pose_convention": (
            "Each pose is an accumulated world_from_camera transform, initialized "
            "to identity for the first frame."
        ),
        "warning": (
            "This is visual odometry, not loop-closing global SLAM. Expect drift, "
            "especially with fast motion, textureless scenes, reflective surfaces, "
            "or poor depth."
        ),
    }
    (output_dir / "session_info.json").write_text(
        json.dumps(info, indent=2, default=str), encoding="utf-8"
    )


def write_summary(
    output_dir: Path,
    rows: list[dict],
    poses: list[np.ndarray],
    calibration_run: bool,
) -> dict:
    transitions = rows[1:] if len(rows) > 1 else []
    successes = sum(bool(row["success"]) for row in transitions)
    failures = len(transitions) - successes
    success_rate = successes / max(1, len(transitions))
    xyz = np.asarray([pose[:3, 3] for pose in poses], dtype=np.float64)
    distances = np.sqrt(np.sum(xyz * xyz, axis=1))
    final_translation_error_m = float(distances[-1])
    final_rotation_error_deg = rotation_angle_deg(poses[-1])

    quality = "not_applicable"
    if calibration_run:
        if success_rate < 0.90:
            quality = "tracking_failures_too_frequent"
        elif final_translation_error_m <= 0.020 and final_rotation_error_deg <= 5.0:
            quality = "good_first_pass"
        else:
            quality = "review_closure_drift"

    summary = {
        "samples": len(rows),
        "successful_transitions": successes,
        "failed_transitions": failures,
        "success_rate_excluding_origin": success_rate,
        "max_distance_from_start_m": float(np.max(distances)),
        "final_translation_closure_error_m": final_translation_error_m,
        "final_rotation_closure_error_deg": final_rotation_error_deg,
        "calibration_quality": quality,
        "quality_thresholds": {
            "minimum_success_rate": 0.90,
            "good_translation_closure_m": 0.020,
            "good_rotation_closure_deg": 5.0,
        },
        "interpretation": (
            "For a calibration run, the operator should return the D405 to its "
            "starting pose before the final hold. Closure error then estimates "
            "short-run marker-free odometry drift; it is not an absolute accuracy guarantee."
        ),
    }
    (output_dir / "summary.json").write_text(
        json.dumps(summary, indent=2), encoding="utf-8"
    )
    return summary


def main() -> int:
    args = parse_args()
    cv2, o3d, rs = require_modules()
    if args.process_every < 1:
        raise SystemExit("--process-every must be >= 1")
    if args.queue_size < 1:
        raise SystemExit("--queue-size must be >= 1")
    if args.warmup_frames < 0:
        raise SystemExit("--warmup-frames must be >= 0")
    if args.duration_s < 0:
        raise SystemExit("--duration-s must be >= 0")
    if args.max_step_m <= 0 or args.max_step_deg <= 0:
        raise SystemExit("--max-step-m and --max-step-deg must be > 0")
    if min(args.settle_s, args.motion_s, args.final_hold_s) < 0:
        raise SystemExit("Calibration phase durations must be >= 0")
    if args.calibration_run and args.motion_s <= 0:
        raise SystemExit("--motion-s must be > 0 for --calibration-run")

    serials = list_devices(rs)
    if args.list:
        return 0
    if not serials:
        return 1

    device_serial = args.device or serials[0]
    if args.calibration_run:
        args.preview = True
        args.output_dir = args.output_dir / datetime.now().strftime(
            "calibration_%Y%m%d_%H%M%S"
        )
    write_session_info(args.output_dir, args, serials, device_serial)
    print(f"Using RealSense device: {device_serial}")
    print(f"Output folder: {args.output_dir}")

    camera = RealSenseD405Camera(
        rs=rs,
        device_serial=device_serial,
        width=args.width,
        height=args.height,
        fps=args.fps,
    )
    camera.start()
    print("Streaming RGB-D odometry. Press Ctrl+C, or q in preview, to stop.")
    if args.async_capture:
        print("Async capture enabled: processing newest available RealSense frame.")
    if args.calibration_run:
        print(
            "Marker-free calibration: hold still, move slowly and return to the "
            "same pose, then hold still again. No ArUco marker is used."
        )

    jacobian = make_jacobian(o3d, args.method)
    option = o3d.pipelines.odometry.OdometryOption()
    option.depth_diff_max = 0.03
    option.depth_min = 0.05
    option.depth_max = args.max_depth_m

    rows: list[dict] = []
    poses: list[np.ndarray] = []
    pose_world_from_camera = np.eye(4, dtype=np.float64)
    previous_rgbd = None
    intrinsic = None
    processed_count = 0
    tracking_start_time = None
    first_capture_time = None
    capture_reader = LatestFrameReader(camera, args.queue_size) if args.async_capture else None
    if capture_reader is not None:
        capture_reader.start()

    try:
        last_warmup_frame = None
        for warmup_index in range(args.warmup_frames):
            last_warmup_frame = (
                capture_reader.get() if capture_reader is not None else camera.get_frame()
            )
            if args.preview:
                warmup_view = last_warmup_frame.rgb.copy()
                cv2.putText(
                    warmup_view,
                    f"CAMERA WARMUP {warmup_index + 1}/{args.warmup_frames}",
                    (18, 42),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.9,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("D405 Marker-Free Trajectory", warmup_view)
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    print("Stopped during camera warmup.")
                    return 1

        calibration_start_time = time.monotonic()
        last_phase = None
        max_frames = args.frames
        if args.calibration_run:
            calibration_total_s = args.settle_s + args.motion_s + args.final_hold_s
            max_frames = max(
                max_frames,
                int(np.ceil(calibration_total_s * max(args.fps, 1) * 1.5)),
            )

        for frame_index in range(max_frames):
            frame = capture_reader.get() if capture_reader is not None else camera.get_frame()
            if frame.depth_scale is None:
                raise RuntimeError("RealSense depth scale is unavailable.")

            now = time.monotonic()
            if args.calibration_run:
                phase, phase_remaining_s = calibration_phase(
                    now - calibration_start_time, args
                )
                if phase == "complete":
                    break
            else:
                phase, phase_remaining_s = "tracking", 0.0

            if phase != last_phase:
                print(f"\n{calibration_prompt(phase)}")
                print("\a", end="", flush=True)
                last_phase = phase

            # The initial hold is an automatic countdown, not part of the saved
            # trajectory. The first frame after it becomes the marker-free origin.
            if phase == "initial_hold":
                preview = frame.rgb.copy()
                cv2.putText(
                    preview,
                    calibration_prompt(phase),
                    (18, 42),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.78,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    preview,
                    f"Starting in {phase_remaining_s:4.1f} s",
                    (18, 82),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.9,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("D405 Marker-Free Trajectory", preview)
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
                continue

            if tracking_start_time is None:
                tracking_start_time = now
            if (
                not args.calibration_run
                and args.duration_s > 0
                and now - tracking_start_time >= args.duration_s
            ):
                break

            should_process = (frame_index % args.process_every) == 0
            success = True
            step_translation_m = 0.0
            step_rotation_deg = 0.0

            if not should_process:
                if args.preview:
                    cv2.imshow("D405 Marker-Free Trajectory", frame.rgb)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        break
                continue

            rgb_for_odom, depth_for_odom, intrinsics_for_odom, odom_width, odom_height = (
                prepare_odometry_inputs(
                    cv2,
                    frame.rgb,
                    frame.depth,
                    frame.intrinsics,
                    args.odom_width,
                    args.odom_height,
                )
            )

            if intrinsic is None:
                intrinsic = make_o3d_intrinsic(
                    o3d, intrinsics_for_odom, odom_width, odom_height
                )

            current_rgbd = make_rgbd_image(
                o3d,
                cv2,
                rgb_for_odom,
                depth_for_odom,
                frame.depth_scale,
                args.max_depth_m,
            )

            if previous_rgbd is not None:
                success, relative_prev_to_curr, _ = (
                    o3d.pipelines.odometry.compute_rgbd_odometry(
                        previous_rgbd,
                        current_rgbd,
                        intrinsic,
                        np.eye(4),
                        jacobian,
                        option,
                    )
                )
                if success:
                    step_translation_m = float(
                        np.sqrt(np.sum(relative_prev_to_curr[:3, 3] ** 2))
                    )
                    step_rotation_deg = rotation_angle_deg(relative_prev_to_curr)
                    if (
                        step_translation_m > args.max_step_m
                        or step_rotation_deg > args.max_step_deg
                    ):
                        success = False
                        if not args.quiet:
                            print(
                                f"frame={frame_index} rejected_false_jump "
                                f"step_m={step_translation_m:.3f} "
                                f"step_deg={step_rotation_deg:.1f}"
                            )
                if success:
                    # Open3D returns a transform from previous camera coordinates
                    # into current camera coordinates. Accumulate as world_from_camera.
                    pose_world_from_camera = (
                        pose_world_from_camera @ np.linalg.inv(relative_prev_to_curr)
                    )
                elif not args.quiet:
                    print(f"frame={frame_index} odometry_failed_using_previous_pose")

            rows.append(
                {
                    "processed_index": processed_count,
                    "frame_index": frame_index,
                    "timestamp_s": (
                        0.0
                        if first_capture_time is None
                        else frame.capture_time - first_capture_time
                    ),
                    "capture_time": frame.capture_time,
                    "receive_time": frame.receive_time,
                    "phase": phase,
                    "success": bool(success),
                    "step_translation_m": step_translation_m,
                    "step_rotation_deg": step_rotation_deg,
                }
            )
            if first_capture_time is None:
                first_capture_time = frame.capture_time
            poses.append(pose_world_from_camera.copy())
            previous_rgbd = current_rgbd
            processed_count += 1

            xyz = pose_world_from_camera[:3, 3]
            elapsed = max(time.monotonic() - tracking_start_time, 1e-9)
            odom_hz = 0.0 if processed_count <= 1 else processed_count / elapsed
            if (
                not args.quiet
                and args.status_every > 0
                and processed_count % args.status_every == 0
            ):
                capture_status = ""
                if capture_reader is not None:
                    capture_status = (
                        f" captured={capture_reader.captured_count}"
                        f" dropped={capture_reader.dropped_count}"
                    )
                print(
                    f"frame={frame_index} processed={processed_count} "
                    f"success={success} odom_hz={odom_hz:.2f} "
                    f"pose_xyz_m={xyz[0]:.4f},{xyz[1]:.4f},{xyz[2]:.4f}"
                    f"{capture_status}"
                )

            if args.save_every > 0 and frame_index % args.save_every == 0:
                args.output_dir.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(
                    str(args.output_dir / f"rgb_{frame_index:06d}.png"), frame.rgb
                )

            if args.preview:
                preview = frame.rgb.copy()
                status = "OK" if success else "ODOM FAIL"
                prompt = calibration_prompt(phase)
                if args.calibration_run:
                    prompt = f"{prompt}  {phase_remaining_s:4.1f}s"
                cv2.putText(
                    preview,
                    prompt,
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.62,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    preview,
                    (
                        f"{status} {odom_hz:.1f}Hz "
                        f"xyz=({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) m"
                    ),
                    (10, 62),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.62,
                    (0, 255, 0) if success else (0, 0, 255),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("D405 Marker-Free Trajectory", preview)
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        if capture_reader is not None:
            capture_reader.stop()
        camera.stop()
        cv2.destroyAllWindows()

    if poses:
        save_trajectory(args.output_dir, rows, poses)
        summary = write_summary(args.output_dir, rows, poses, args.calibration_run)
        print(f"Saved trajectory to {args.output_dir}")
        print(
            "Tracking success: "
            f"{summary['success_rate_excluding_origin'] * 100:.1f}%"
        )
        if args.calibration_run:
            print(
                "Return-to-start closure error: "
                f"{summary['final_translation_closure_error_m'] * 1000:.1f} mm, "
                f"{summary['final_rotation_closure_error_deg']:.2f} deg"
            )
            print(f"Calibration assessment: {summary['calibration_quality']}")
    else:
        print("No marker-free trajectory samples were recorded.")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
