#!/usr/bin/env python3
"""Record an iPhone/Record3D wrist trajectory and save a zeroed hand-frame pose.

This pipeline is intentionally independent from the D405 pipeline. It answers
one question cleanly: can the iPhone alone provide trustworthy wrist XYZ and
orientation for the hand?
"""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np


SCRIPT_DIR = Path(__file__).resolve().parent
IPHONE_WRIST_ROOT = SCRIPT_DIR.parents[0]
PROJECT_ROOT = SCRIPT_DIR.parents[1]
WRIST_CAMERA_SCRIPTS = PROJECT_ROOT / "wrist_camera" / "scripts"
if str(WRIST_CAMERA_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(WRIST_CAMERA_SCRIPTS))

from apply_hand_camera_extrinsic import euler_xyz_deg, rotation_vector_deg


POSE_COLUMNS = [f"pose_{index}" for index in range(16)]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device-index", type=int, default=0)
    parser.add_argument(
        "--duration-s",
        type=float,
        default=0.0,
        help="0 records until q/Ctrl+C/preview close. Positive value auto-stops.",
    )
    parser.add_argument("--samples", type=int, default=0, help="0 means no fixed sample limit.")
    parser.add_argument(
        "--zero-seconds",
        type=float,
        default=1.5,
        help="Length of the still window used as the zero/reference pose.",
    )
    parser.add_argument(
        "--zero-search-seconds",
        type=float,
        default=6.0,
        help="Search this many initial seconds and use the stillest zero window.",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=Path("iphone_wrist/recordings"),
    )
    parser.add_argument("--session-name")
    parser.add_argument(
        "--calibration",
        type=Path,
        default=Path("iphone_wrist/calibration/iphone_to_hand_axes.json"),
    )
    parser.add_argument(
        "--html",
        action="store_true",
        help="Generate trajectory_3d_animation.html after recording.",
    )
    parser.add_argument(
        "--no-preview",
        action="store_true",
        help="Disable the lightweight live status window.",
    )
    parser.add_argument(
        "--preview-every",
        type=int,
        default=6,
        help="Update the live trace preview every N iPhone samples.",
    )
    parser.add_argument(
        "--position-only",
        action="store_true",
        help=(
            "Lock the output orientation to zero and use the iPhone only for XYZ. "
            "Raw orientation is still captured in raw_record3d_pose.csv."
        ),
    )
    return parser.parse_args()


def safe_print(message: str) -> None:
    try:
        print(message, flush=True)
    except OSError:
        pass


def quaternion_xyzw_to_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    quat = np.array([qx, qy, qz, qw], dtype=float)
    norm = float(np.linalg.norm(quat))
    if norm <= 0.0 or not np.isfinite(norm):
        return np.eye(3)
    x, y, z, w = quat / norm
    return np.array(
        [
            [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * z * w, 2 * x * z + 2 * y * w],
            [2 * x * y + 2 * z * w, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * x * w],
            [2 * x * z - 2 * y * w, 2 * y * z + 2 * x * w, 1 - 2 * x * x - 2 * y * y],
        ],
        dtype=float,
    )


def quaternion_wxyz_from_rotation(rotation: np.ndarray) -> np.ndarray:
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        quat = np.array(
            [
                0.25 * scale,
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
            ],
            dtype=float,
        )
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = np.sqrt(max(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[2, 1] - rotation[1, 2]) / scale,
                    0.25 * scale,
                    (rotation[0, 1] + rotation[1, 0]) / scale,
                    (rotation[0, 2] + rotation[2, 0]) / scale,
                ],
                dtype=float,
            )
        elif index == 1:
            scale = np.sqrt(max(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[0, 2] - rotation[2, 0]) / scale,
                    (rotation[0, 1] + rotation[1, 0]) / scale,
                    0.25 * scale,
                    (rotation[1, 2] + rotation[2, 1]) / scale,
                ],
                dtype=float,
            )
        else:
            scale = np.sqrt(max(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1], 0.0)) * 2.0
            quat = np.array(
                [
                    (rotation[1, 0] - rotation[0, 1]) / scale,
                    (rotation[0, 2] + rotation[2, 0]) / scale,
                    (rotation[1, 2] + rotation[2, 1]) / scale,
                    0.25 * scale,
                ],
                dtype=float,
            )
    norm = float(np.linalg.norm(quat))
    if norm <= 0.0 or not np.isfinite(norm):
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    quat /= norm
    if quat[0] < 0.0:
        quat *= -1.0
    return quat


def pose_matrix_from_record3d(camera_pose) -> np.ndarray:
    pose = np.eye(4, dtype=float)
    pose[:3, :3] = quaternion_xyzw_to_matrix(
        camera_pose.qx,
        camera_pose.qy,
        camera_pose.qz,
        camera_pose.qw,
    )
    pose[:3, 3] = [camera_pose.tx, camera_pose.ty, camera_pose.tz]
    return pose


def rigid_inverse(transform: np.ndarray) -> np.ndarray:
    inverse = np.eye(4, dtype=float)
    inverse[:3, :3] = transform[:3, :3].T
    inverse[:3, 3] = -inverse[:3, :3] @ transform[:3, 3]
    return inverse


def average_quaternion_wxyz(quaternions: np.ndarray) -> np.ndarray:
    if len(quaternions) == 0:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    reference = quaternions[0].copy()
    aligned = []
    for quat in quaternions:
        q = quat.copy()
        if float(np.dot(reference, q)) < 0.0:
            q *= -1.0
        aligned.append(q)
    mean = np.mean(np.stack(aligned, axis=0), axis=0)
    norm = float(np.linalg.norm(mean))
    if norm <= 0.0 or not np.isfinite(norm):
        return reference
    mean /= norm
    if mean[0] < 0.0:
        mean *= -1.0
    return mean


def reference_pose_from_initial_window(
    raw_rows: list[dict], zero_seconds: float, zero_search_seconds: float
) -> tuple[np.ndarray, int, tuple[float, float], list[float]]:
    if not raw_rows:
        raise SystemExit("No iPhone samples were recorded.")
    zero_seconds = max(float(zero_seconds), 0.0)
    zero_search_seconds = max(float(zero_search_seconds), zero_seconds)
    times = np.array([float(row["timestamp_s"]) for row in raw_rows], dtype=float)
    xyz = np.array(
        [[row["raw_tx_m"], row["raw_ty_m"], row["raw_tz_m"]] for row in raw_rows],
        dtype=float,
    )
    best_score: float | None = None
    best_mask: np.ndarray | None = None
    best_window = (0.0, zero_seconds)
    if zero_seconds > 0 and len(raw_rows) >= 3:
        max_start = min(float(times[-1] - zero_seconds), zero_search_seconds - zero_seconds)
        if max_start >= 0:
            for start in np.arange(0.0, max_start + 1e-9, 0.05):
                stop = start + zero_seconds
                mask = (times >= start) & (times <= stop)
                if int(mask.sum()) < 10:
                    continue
                ranges = xyz[mask].max(axis=0) - xyz[mask].min(axis=0)
                score = float(np.linalg.norm(ranges))
                if best_score is None or score < best_score:
                    best_score = score
                    best_mask = mask
                    best_window = (float(start), float(stop))
    if best_mask is not None:
        window = [row for row, keep in zip(raw_rows, best_mask) if keep]
    else:
        window = [
            row for row in raw_rows
            if float(row["timestamp_s"]) <= zero_seconds
        ]
    if len(window) < 3:
        window = raw_rows[: min(len(raw_rows), 10)]
        best_window = (
            float(window[0]["timestamp_s"]),
            float(window[-1]["timestamp_s"]),
        )
    translations = np.array(
        [[row["raw_tx_m"], row["raw_ty_m"], row["raw_tz_m"]] for row in window],
        dtype=float,
    )
    quats = np.array(
        [[row["raw_qw"], row["raw_qx"], row["raw_qy"], row["raw_qz"]] for row in window],
        dtype=float,
    )
    q_mean = average_quaternion_wxyz(quats)
    reference = np.eye(4, dtype=float)
    reference[:3, :3] = quat_wxyz_to_rotation(q_mean)
    reference[:3, 3] = np.mean(translations, axis=0)
    translation_range_mm = ((translations.max(axis=0) - translations.min(axis=0)) * 1000.0).round(3).tolist()
    return reference, len(window), best_window, translation_range_mm


def quat_wxyz_to_rotation(quat: np.ndarray) -> np.ndarray:
    q = np.array(quat, dtype=float)
    norm = float(np.linalg.norm(q))
    if norm <= 0.0 or not np.isfinite(norm):
        return np.eye(3)
    w, x, y, z = q / norm
    return np.array(
        [
            [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * z * w, 2 * x * z + 2 * y * w],
            [2 * x * y + 2 * z * w, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * x * w],
            [2 * x * z - 2 * y * w, 2 * y * z + 2 * x * w, 1 - 2 * x * x - 2 * y * y],
        ],
        dtype=float,
    )


def load_axis_calibration(path: Path) -> tuple[dict, np.ndarray, np.ndarray, np.ndarray]:
    if not path.exists():
        raise SystemExit(f"iPhone wrist axis calibration not found: {path}")
    config = json.loads(path.read_text(encoding="utf-8"))
    axis = np.asarray(config["hand_axes_in_iphone_zeroed_frame"], dtype=float)
    if axis.shape != (3, 3):
        raise SystemExit("hand_axes_in_iphone_zeroed_frame must be a 3x3 matrix.")
    if not np.allclose(axis @ axis.T, np.eye(3), atol=1e-8):
        raise SystemExit("hand_axes_in_iphone_zeroed_frame must be orthonormal.")
    if not np.isclose(float(np.linalg.det(axis)), 1.0, atol=1e-8):
        raise SystemExit("hand_axes_in_iphone_zeroed_frame must be right-handed, determinant +1.")
    translation = np.asarray(config.get("translation_m_in_hand_frame", [0, 0, 0]), dtype=float)
    if translation.shape != (3,):
        raise SystemExit("translation_m_in_hand_frame must contain exactly 3 values.")
    wrist_offset = np.asarray(
        config.get("wrist_position_in_iphone_zeroed_frame_m", [0, 0, 0]),
        dtype=float,
    )
    if wrist_offset.shape != (3,):
        raise SystemExit("wrist_position_in_iphone_zeroed_frame_m must contain exactly 3 values.")
    return config, axis, translation, wrist_offset


def remap_pose_to_hand(relative_pose: np.ndarray, axis_hand_from_iphone: np.ndarray, translation: np.ndarray) -> np.ndarray:
    pose = np.eye(4, dtype=float)
    pose[:3, :3] = axis_hand_from_iphone @ relative_pose[:3, :3] @ axis_hand_from_iphone.T
    pose[:3, 3] = axis_hand_from_iphone @ relative_pose[:3, 3] + translation
    return pose


def apply_wrist_pivot_offset(
    relative_phone_pose: np.ndarray,
    wrist_position_in_phone_zeroed_frame_m: np.ndarray,
) -> np.ndarray:
    """Convert phone-camera relative pose to wrist-pivot relative pose.

    Record3D tracks the iPhone camera/device origin. If the desired wrist pivot
    is a fixed vector r away from that origin, pure phone rotation should move
    the camera in an arc but leave the wrist pivot stationary. In the zeroed
    phone frame:

        p_wrist = p_phone + (R_phone - I) @ r

    where r is the wrist position expressed in the zeroed phone frame.
    """

    result = relative_phone_pose.copy()
    r = np.asarray(wrist_position_in_phone_zeroed_frame_m, dtype=float)
    result[:3, 3] = relative_phone_pose[:3, 3] + (
        relative_phone_pose[:3, :3] - np.eye(3, dtype=float)
    ) @ r
    return result


def make_output_row(index: int, raw_row: dict, hand_pose: np.ndarray) -> dict:
    qw, qx, qy, qz = quaternion_wxyz_from_rotation(hand_pose[:3, :3])
    rx, ry, rz = rotation_vector_deg(hand_pose[:3, :3])
    roll, pitch, yaw = euler_xyz_deg(hand_pose[:3, :3])
    row = {
        "processed_index": index,
        "frame_index": index,
        "timestamp_s": raw_row["timestamp_s"],
        "capture_time": raw_row["capture_time"],
        "receive_time": raw_row["receive_time"],
        "success": True,
        "tx_m": hand_pose[0, 3],
        "ty_m": hand_pose[1, 3],
        "tz_m": hand_pose[2, 3],
        "qw": qw,
        "qx": qx,
        "qy": qy,
        "qz": qz,
        "rotvec_x_deg": rx,
        "rotvec_y_deg": ry,
        "rotvec_z_deg": rz,
        "roll_x_deg": roll,
        "pitch_y_deg": pitch,
        "yaw_z_deg": yaw,
        "raw_tx_m": raw_row["raw_tx_m"],
        "raw_ty_m": raw_row["raw_ty_m"],
        "raw_tz_m": raw_row["raw_tz_m"],
        "pose_reference_frame": "initial_iphone_zeroed_hand_axes",
        "tracked_body_frame": "iphone_wrist",
        "position_source": "record3d_iphone",
        "orientation_source": "record3d_iphone",
    }
    row.update({f"pose_{i}": float(value) for i, value in enumerate(hand_pose.reshape(-1))})
    return row


def write_csv(path: Path, rows: list[dict]) -> None:
    fields = [
        "processed_index",
        "frame_index",
        "timestamp_s",
        "capture_time",
        "receive_time",
        "success",
        "tx_m",
        "ty_m",
        "tz_m",
        "qw",
        "qx",
        "qy",
        "qz",
        "rotvec_x_deg",
        "rotvec_y_deg",
        "rotvec_z_deg",
        "roll_x_deg",
        "pitch_y_deg",
        "yaw_z_deg",
        "raw_tx_m",
        "raw_ty_m",
        "raw_tz_m",
        *POSE_COLUMNS,
        "pose_reference_frame",
        "tracked_body_frame",
        "position_source",
        "orientation_source",
    ]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def project_trace_points(points: np.ndarray) -> np.ndarray:
    view = np.array(
        [
            [0.70710678, 0.0, -0.70710678],
            [-0.40824829, -0.81649658, -0.40824829],
        ],
        dtype=float,
    )
    return points @ view.T


def render_live_trace(
    cv2,
    raw_rows: list[dict],
    args: argparse.Namespace,
    width: int = 820,
    height: int = 680,
) -> np.ndarray:
    canvas = np.full((height, width, 3), (25, 27, 31), dtype=np.uint8)
    cv2.putText(
        canvas,
        "LIVE iPHONE WRIST TRACE",
        (22, 34),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.78,
        (245, 245, 245),
        2,
        cv2.LINE_AA,
    )
    if len(raw_rows) < 2:
        cv2.putText(
            canvas,
            "Waiting for iPhone pose samples...",
            (22, 76),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (0, 220, 255),
            2,
            cv2.LINE_AA,
        )
        return canvas

    try:
        output_rows, summary, poses = process_rows(
            raw_rows,
            args.calibration,
            args.zero_seconds,
            args.zero_search_seconds,
            args.position_only,
        )
    except Exception as exc:
        row = raw_rows[-1]
        cv2.putText(
            canvas,
            f"Preview processing not ready: {type(exc).__name__}: {str(exc)[:80]}",
            (22, 76),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (70, 180, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            f"raw xyz=({row['raw_tx_m']:+.3f}, {row['raw_ty_m']:+.3f}, {row['raw_tz_m']:+.3f}) m",
            (22, 114),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            (220, 220, 220),
            1,
            cv2.LINE_AA,
        )
        return canvas

    xyz = poses[:, :3, 3]
    current_pose = poses[-1]
    axis_length = 0.055
    axis_points = np.stack(
        [
            current_pose[:3, 3],
            current_pose[:3, 3] + current_pose[:3, :3][:, 0] * axis_length,
            current_pose[:3, 3] + current_pose[:3, :3][:, 1] * axis_length,
            current_pose[:3, 3] + current_pose[:3, :3][:, 2] * axis_length,
            np.zeros(3),
        ],
        axis=0,
    )
    projected_all = project_trace_points(np.vstack([xyz, axis_points]))
    projected_path = projected_all[: len(xyz)]
    projected_axes = projected_all[len(xyz) : len(xyz) + 4]
    lower = projected_all.min(axis=0)
    upper = projected_all.max(axis=0)
    center = (lower + upper) * 0.5
    span = np.maximum(upper - lower, 0.08)
    plot_left, plot_top = 40, 96
    plot_width, plot_height = width - 80, height - 210
    scale = min(plot_width / span[0], plot_height / span[1]) * 0.82

    def pixel(point: np.ndarray) -> tuple[int, int]:
        return (
            int(plot_left + plot_width * 0.5 + (point[0] - center[0]) * scale),
            int(plot_top + plot_height * 0.5 + (point[1] - center[1]) * scale),
        )

    cv2.rectangle(
        canvas,
        (plot_left, plot_top),
        (plot_left + plot_width, plot_top + plot_height),
        (65, 68, 75),
        1,
    )
    if len(projected_path) > 1:
        polyline = np.asarray(
            [pixel(point) for point in projected_path],
            dtype=np.int32,
        ).reshape(-1, 1, 2)
        cv2.polylines(canvas, [polyline], False, (235, 170, 70), 3, cv2.LINE_AA)
    cv2.circle(canvas, pixel(projected_path[0]), 6, (50, 210, 80), -1, cv2.LINE_AA)
    cv2.circle(canvas, pixel(projected_path[-1]), 7, (40, 150, 255), -1, cv2.LINE_AA)

    axis_colors = [(0, 0, 255), (0, 255, 0), (255, 0, 0)]
    axis_names = ["X", "Y", "Z"]
    origin_pixel = pixel(projected_axes[0])
    for index, (color, name) in enumerate(zip(axis_colors, axis_names), start=1):
        endpoint = pixel(projected_axes[index])
        cv2.arrowedLine(
            canvas,
            origin_pixel,
            endpoint,
            color,
            3,
            cv2.LINE_AA,
            tipLength=0.22,
        )
        cv2.putText(
            canvas,
            name,
            (endpoint[0] + 4, endpoint[1] - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA,
        )

    current = output_rows[-1]
    xyz_now = current_pose[:3, 3]
    mode = "XYZ ONLY - rotation locked" if args.position_only else "XYZ + rotation"
    zero_info = (
        f"zero {summary['zero_window_start_s']:.2f}-{summary['zero_window_end_s']:.2f}s "
        f"range={summary['zero_translation_range_mm'][0]:.1f},"
        f"{summary['zero_translation_range_mm'][1]:.1f},"
        f"{summary['zero_translation_range_mm'][2]:.1f} mm"
    )
    cv2.putText(
        canvas,
        f"{mode}  samples={len(raw_rows)}  t={current['timestamp_s']:.2f}s",
        (22, height - 80),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        (80, 220, 90),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f"hand xyz=({xyz_now[0]:+.3f}, {xyz_now[1]:+.3f}, {xyz_now[2]:+.3f}) m  {zero_info}",
        (22, height - 47),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        "Press q to stop. Green=start, orange=current. Axes: X red, Y green, Z blue.",
        (22, height - 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (210, 210, 210),
        1,
        cv2.LINE_AA,
    )
    return canvas


def capture_raw_rows(args: argparse.Namespace) -> tuple[list[dict], str, str | None]:
    from record3d import Record3DStream

    devices = Record3DStream.get_connected_devices()
    safe_print(f"Record3D connected devices: {len(devices)}")
    for index, device in enumerate(devices):
        safe_print(f"  [{index}] product_id={device.product_id} udid={device.udid}")
    if not devices:
        safe_print(
            "No iPhone Record3D stream is visible. Unlock the phone, trust this computer, "
            "open Record3D, and start USB streaming."
        )
        return [], "no_device", None
    if args.device_index >= len(devices):
        raise SystemExit(f"--device-index {args.device_index} is out of range.")

    event = threading.Event()

    def on_new_frame() -> None:
        event.set()

    def on_stream_stopped() -> None:
        safe_print("Record3D stream stopped.")

    stream = Record3DStream()
    stream.on_new_frame = on_new_frame
    stream.on_stream_stopped = on_stream_stopped
    safe_print(f"Connecting to iPhone device index {args.device_index}...")
    stream.connect(devices[args.device_index])
    time.sleep(1.0)

    cv2 = None
    if not args.no_preview:
        try:
            import cv2 as cv2_module
            cv2 = cv2_module
        except ImportError:
            cv2 = None

    rows: list[dict] = []
    first_time: float | None = None
    start = time.monotonic()
    stop_reason = "completed"
    recorder_error: str | None = None
    try:
        while True:
            elapsed = time.monotonic() - start
            if args.duration_s > 0 and elapsed >= args.duration_s:
                stop_reason = "duration"
                break
            if args.samples > 0 and len(rows) >= args.samples:
                stop_reason = "samples"
                break
            if not event.wait(timeout=1.0):
                continue
            event.clear()
            receive_time = time.monotonic()
            camera_pose = stream.get_camera_pose()
            if camera_pose is None:
                continue
            if first_time is None:
                first_time = receive_time
            pose = pose_matrix_from_record3d(camera_pose)
            qw, qx, qy, qz = quaternion_wxyz_from_rotation(pose[:3, :3])
            row = {
                "processed_index": len(rows),
                "timestamp_s": receive_time - first_time,
                "capture_time": receive_time,
                "receive_time": receive_time,
                "raw_tx_m": float(pose[0, 3]),
                "raw_ty_m": float(pose[1, 3]),
                "raw_tz_m": float(pose[2, 3]),
                "raw_qw": float(qw),
                "raw_qx": float(qx),
                "raw_qy": float(qy),
                "raw_qz": float(qz),
            }
            rows.append(row)

            if len(rows) <= 3 or len(rows) % 120 == 0:
                safe_print(
                    f"sample={len(rows)} raw_xyz=({pose[0,3]:+.4f}, {pose[1,3]:+.4f}, {pose[2,3]:+.4f}) m"
                )
            if cv2 is not None and len(rows) % max(1, args.preview_every) == 0:
                preview = render_live_trace(cv2, rows, args)
                cv2.imshow("iPhone Wrist Pose", preview)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    stop_reason = "preview_quit"
                    break
                try:
                    if cv2.getWindowProperty("iPhone Wrist Pose", cv2.WND_PROP_VISIBLE) < 1:
                        stop_reason = "preview_closed"
                        break
                except Exception:
                    pass
    except KeyboardInterrupt:
        stop_reason = "keyboard_interrupt"
    except BaseException as exc:
        stop_reason = "recorder_error"
        recorder_error = f"{type(exc).__name__}: {exc}"
        safe_print(f"Recorder error after {len(rows)} samples; saving captured rows anyway: {recorder_error}")
    finally:
        try:
            stream.disconnect()
        except Exception:
            pass
        if cv2 is not None:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass

    return rows, stop_reason, recorder_error


def process_rows(
    raw_rows: list[dict],
    calibration_path: Path,
    zero_seconds: float,
    zero_search_seconds: float | None = None,
    position_only: bool = False,
) -> tuple[list[dict], dict, np.ndarray]:
    config, axis, translation, wrist_offset = load_axis_calibration(calibration_path)
    if zero_search_seconds is None:
        zero_search_seconds = zero_seconds
    reference_pose, reference_count, zero_window, zero_translation_range_mm = (
        reference_pose_from_initial_window(raw_rows, zero_seconds, zero_search_seconds)
    )
    reference_inverse = rigid_inverse(reference_pose)
    output_rows = []
    poses = []
    for index, raw_row in enumerate(raw_rows):
        raw_pose = np.eye(4, dtype=float)
        raw_pose[:3, :3] = quat_wxyz_to_rotation(
            np.array([raw_row["raw_qw"], raw_row["raw_qx"], raw_row["raw_qy"], raw_row["raw_qz"]], dtype=float)
        )
        raw_pose[:3, 3] = [raw_row["raw_tx_m"], raw_row["raw_ty_m"], raw_row["raw_tz_m"]]
        relative = reference_inverse @ raw_pose
        relative = apply_wrist_pivot_offset(relative, wrist_offset)
        hand_pose = remap_pose_to_hand(relative, axis, translation)
        if position_only:
            hand_pose[:3, :3] = np.eye(3, dtype=float)
        output_rows.append(make_output_row(index, raw_row, hand_pose))
        poses.append(hand_pose)
    xyz = np.stack([pose[:3, 3] for pose in poses], axis=0)
    rotations = np.stack([pose[:3, :3] for pose in poses], axis=0)
    rot_degrees = np.array(
        [
            np.linalg.norm(rotation_vector_deg(rotation))
            for rotation in rotations
        ],
        dtype=float,
    )
    summary = {
        "calibration_file": str(calibration_path.resolve()),
        "calibration_name": config.get("calibration_name"),
        "calibration_provisional": bool(config.get("provisional", False)),
        "position_only_output": bool(position_only),
        "zero_seconds_requested": float(zero_seconds),
        "zero_search_seconds": float(zero_search_seconds),
        "zero_window_start_s": float(zero_window[0]),
        "zero_window_end_s": float(zero_window[1]),
        "zero_sample_count": int(reference_count),
        "zero_translation_range_mm": zero_translation_range_mm,
        "hand_coordinate_convention": config.get("hand_coordinate_convention", {}),
        "axis_matrix_hand_from_iphone_zeroed": axis.tolist(),
        "translation_m_in_hand_frame": translation.tolist(),
        "wrist_position_in_iphone_zeroed_frame_m": wrist_offset.tolist(),
        "wrist_position_in_hand_frame_m": (axis @ wrist_offset).round(6).tolist(),
        "sample_count": len(output_rows),
        "duration_s": float(output_rows[-1]["timestamp_s"]) if output_rows else 0.0,
        "estimated_hz": float((len(output_rows) - 1) / output_rows[-1]["timestamp_s"]) if len(output_rows) > 1 and output_rows[-1]["timestamp_s"] > 0 else None,
        "xyz_min_m": xyz.min(axis=0).round(6).tolist(),
        "xyz_max_m": xyz.max(axis=0).round(6).tolist(),
        "final_xyz_m": xyz[-1].round(6).tolist(),
        "max_distance_from_start_m": float(np.linalg.norm(xyz, axis=1).max()),
        "final_distance_from_start_m": float(np.linalg.norm(xyz[-1])),
        "max_rotation_from_start_deg": float(rot_degrees.max()),
        "final_rotation_from_start_deg": float(rot_degrees[-1]),
        "final_rpy_deg": {
            key: float(output_rows[-1][key])
            for key in ["roll_x_deg", "pitch_y_deg", "yaw_z_deg"]
        } if output_rows else {},
    }
    return output_rows, summary, np.stack(poses, axis=0)


def write_raw_csv(path: Path, raw_rows: list[dict]) -> None:
    fields = [
        "processed_index",
        "timestamp_s",
        "capture_time",
        "receive_time",
        "raw_tx_m",
        "raw_ty_m",
        "raw_tz_m",
        "raw_qw",
        "raw_qx",
        "raw_qy",
        "raw_qz",
    ]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for row in raw_rows:
            writer.writerow(row)


def generate_html(output_dir: Path, position_only: bool = False) -> int:
    visualizer = PROJECT_ROOT / "wrist_camera" / "scripts" / "visualize_offline_pose_3d_animation.py"
    if not visualizer.exists():
        safe_print(f"HTML visualizer not found: {visualizer}")
        return 2
    command = [
        sys.executable,
        str(visualizer),
        "--trajectory",
        str(output_dir / "trajectory.csv"),
        "--output",
        str(output_dir / "trajectory_3d_animation.html"),
        "--stride",
        "1",
        "--axis-scale",
        "0.035",
        "--frame-ms",
        "17",
        "--playback-hz",
        "60",
        "--axis-label-prefix",
        "hand",
        "--title",
        "iPhone-only Wrist XYZ - Rotation Locked"
        if position_only
        else "iPhone-only Wrist Pose - Zeroed Hand Frame",
    ]
    return int(subprocess.run(command, check=False).returncode)


def main() -> int:
    args = parse_args()
    session_name = args.session_name or datetime.now().strftime("iphone_wrist_%Y%m%d_%H%M%S")
    output_dir = (args.output_root / session_name).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    safe_print("")
    safe_print("iPhone-only wrist pose test")
    safe_print(f"Session: {session_name}")
    safe_print(f"Zero window: stillest {args.zero_seconds:.1f} seconds inside the first {args.zero_search_seconds:.1f} seconds")
    safe_print("Keep the hand still for the first moment; then translate/rotate normally.")
    safe_print("Press q in the preview, close the preview, or press Ctrl+C once to stop.")
    safe_print("")

    raw_rows, stop_reason, recorder_error = capture_raw_rows(args)
    if not raw_rows:
        (output_dir / "summary.json").write_text(
            json.dumps(
                {
                    "session": session_name,
                    "stop_reason": stop_reason,
                    "recorder_error": recorder_error,
                    "sample_count": 0,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        return 3

    write_raw_csv(output_dir / "raw_record3d_pose.csv", raw_rows)
    rows, summary, poses = process_rows(
        raw_rows,
        args.calibration,
        args.zero_seconds,
        args.zero_search_seconds,
        args.position_only,
    )
    write_csv(output_dir / "trajectory.csv", rows)
    np.save(output_dir / "poses.npy", poses)
    summary.update(
        {
            "session": session_name,
            "output_dir": str(output_dir),
            "trajectory_csv": str(output_dir / "trajectory.csv"),
            "raw_record3d_csv": str(output_dir / "raw_record3d_pose.csv"),
            "stop_reason": stop_reason,
            "recorder_error": recorder_error,
        }
    )
    (output_dir / "summary.json").write_text(
        json.dumps(summary, indent=2) + "\n",
        encoding="utf-8",
    )
    html_code = 0
    if args.html:
        safe_print("Creating iPhone-only 60 Hz HTML replay...")
        html_code = generate_html(output_dir, args.position_only)
        if html_code == 0:
            safe_print(f"Saved HTML replay: {output_dir / 'trajectory_3d_animation.html'}")
        else:
            safe_print(f"HTML replay generation failed with exit code {html_code}.")
    safe_print(json.dumps(summary, indent=2))
    return html_code


if __name__ == "__main__":
    raise SystemExit(main())
