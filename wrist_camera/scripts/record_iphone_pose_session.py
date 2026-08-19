#!/usr/bin/env python3
"""Record iPhone Record3D/ARKit pose samples to a DexUMI-style trajectory CSV."""

from __future__ import annotations

import argparse
import csv
import json
import os
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
from record3d import Record3DStream

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[1]
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from apply_hand_camera_extrinsic import euler_xyz_deg, rotation_vector_deg


def safe_print(message: str) -> None:
    try:
        print(message, flush=True)
    except OSError:
        pass


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device-index", type=int, default=0)
    parser.add_argument(
        "--duration-s",
        type=float,
        default=0.0,
        help="0 records until Ctrl+C.",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=Path("wrist_camera/recordings"),
    )
    parser.add_argument("--session-name")
    parser.add_argument("--samples", type=int, default=0, help="0 means no fixed limit.")
    parser.add_argument(
        "--stop-file",
        type=Path,
        help="Stop recording gracefully when this file appears.",
    )
    parser.add_argument(
        "--live-pose-json",
        type=Path,
        help="Optional file updated while recording with the latest relative iPhone orientation.",
    )
    return parser.parse_args()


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


def write_rows(path: Path, rows: list[dict]) -> None:
    pose_columns = [f"pose_{index}" for index in range(16)]
    fields = [
        "processed_index",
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
        *pose_columns,
        "pose_reference_frame",
        "tracked_body_frame",
    ]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def atomic_write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(payload, separators=(",", ":"))
    tmp = path.with_name(f"{path.name}.{os.getpid()}.tmp")
    tmp.write_text(text, encoding="utf-8")
    for _ in range(5):
        try:
            tmp.replace(path)
            return
        except PermissionError:
            time.sleep(0.01)
    # On Windows, a reader or sync client can briefly lock the destination.
    # The live preview can tolerate a rare non-atomic direct write much better
    # than the real iPhone pose recorder crashing and losing the CSV.
    try:
        path.write_text(text, encoding="utf-8")
    finally:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass


def quaternion_wxyz_from_rotation(rotation: np.ndarray) -> tuple[float, float, float, float]:
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        values = (
            0.25 * scale,
            (rotation[2, 1] - rotation[1, 2]) / scale,
            (rotation[0, 2] - rotation[2, 0]) / scale,
            (rotation[1, 0] - rotation[0, 1]) / scale,
        )
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = np.sqrt(max(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2], 0.0)) * 2.0
            values = (
                (rotation[2, 1] - rotation[1, 2]) / scale,
                0.25 * scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
            )
        elif index == 1:
            scale = np.sqrt(max(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2], 0.0)) * 2.0
            values = (
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                0.25 * scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
            )
        else:
            scale = np.sqrt(max(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1], 0.0)) * 2.0
            values = (
                (rotation[1, 0] - rotation[0, 1]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
                0.25 * scale,
            )
    quat = np.asarray(values, dtype=float)
    norm = float(np.linalg.norm(quat))
    if norm <= 0.0 or not np.isfinite(norm):
        return 1.0, 0.0, 0.0, 0.0
    quat /= norm
    if quat[0] < 0.0:
        quat *= -1.0
    return tuple(float(value) for value in quat)


def main() -> int:
    args = parse_args()
    devices = Record3DStream.get_connected_devices()
    safe_print(f"Record3D connected devices: {len(devices)}")
    for index, device in enumerate(devices):
        safe_print(f"  [{index}] product_id={device.product_id} udid={device.udid}")
    if not devices:
        safe_print(
            "No iPhone Record3D stream is visible. Unlock the phone, trust this computer, "
            "open Record3D, and start USB streaming."
        )
        return 2
    if args.device_index >= len(devices):
        raise SystemExit(f"--device-index {args.device_index} is out of range.")

    session_name = args.session_name or datetime.now().strftime("iphone_pose_%Y%m%d_%H%M%S")
    output_dir = (args.output_root / session_name / "sidecars" / "iphone_pose").resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    trajectory_path = output_dir / "trajectory.csv"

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

    rows: list[dict] = []
    first_time: float | None = None
    initial_rotation_inverse: np.ndarray | None = None
    start = time.monotonic()
    stop_reason = "completed"
    recorder_error: str | None = None
    try:
        while True:
            if args.stop_file is not None and args.stop_file.exists():
                stop_reason = "stop_file"
                break
            if args.duration_s > 0 and time.monotonic() - start >= args.duration_s:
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
            if initial_rotation_inverse is None:
                initial_rotation_inverse = pose[:3, :3].T
            relative_rotation = initial_rotation_inverse @ pose[:3, :3]
            relative_quat = quaternion_wxyz_from_rotation(relative_rotation)
            relative_roll_deg, relative_pitch_deg, relative_yaw_deg = euler_xyz_deg(relative_rotation)
            rx_deg, ry_deg, rz_deg = rotation_vector_deg(pose[:3, :3])
            roll_deg, pitch_deg, yaw_deg = euler_xyz_deg(pose[:3, :3])
            row = {
                "processed_index": len(rows),
                "timestamp_s": receive_time - first_time,
                "capture_time": receive_time,
                "receive_time": receive_time,
                "success": True,
                "tx_m": pose[0, 3],
                "ty_m": pose[1, 3],
                "tz_m": pose[2, 3],
                "qw": camera_pose.qw,
                "qx": camera_pose.qx,
                "qy": camera_pose.qy,
                "qz": camera_pose.qz,
                "rotvec_x_deg": rx_deg,
                "rotvec_y_deg": ry_deg,
                "rotvec_z_deg": rz_deg,
                "roll_x_deg": roll_deg,
                "pitch_y_deg": pitch_deg,
                "yaw_z_deg": yaw_deg,
                "pose_reference_frame": "record3d_arkit_world",
                "tracked_body_frame": "iphone_camera",
            }
            row.update({f"pose_{index}": value for index, value in enumerate(pose.reshape(-1))})
            rows.append(row)
            if args.live_pose_json is not None:
                try:
                    atomic_write_json(
                        args.live_pose_json,
                        {
                            "sample_index": len(rows) - 1,
                            "capture_time": receive_time,
                            "relative_qw": relative_quat[0],
                            "relative_qx": relative_quat[1],
                            "relative_qy": relative_quat[2],
                            "relative_qz": relative_quat[3],
                            "relative_roll_x_deg": relative_roll_deg,
                            "relative_pitch_y_deg": relative_pitch_deg,
                            "relative_yaw_z_deg": relative_yaw_deg,
                            "reference": "initial_iphone_orientation_from_current_iphone_orientation",
                        },
                    )
                except OSError as exc:
                    safe_print(f"Warning: live iPhone orientation update skipped: {exc}")
            if len(rows) <= 3 or len(rows) % 120 == 0:
                safe_print(
                    f"sample={len(rows)} "
                    f"xyz=({pose[0, 3]:+.4f}, {pose[1, 3]:+.4f}, {pose[2, 3]:+.4f}) m "
                    f"rpy=({roll_deg:+.1f}, {pitch_deg:+.1f}, {yaw_deg:+.1f}) deg"
                )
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

    if rows:
        write_rows(trajectory_path, rows)
        poses = np.array(
            [
                [row[f"pose_{index}"] for index in range(16)]
                for row in rows
            ],
            dtype=float,
        ).reshape(len(rows), 4, 4)
        np.save(output_dir / "poses.npy", poses)
    duration = rows[-1]["timestamp_s"] if rows else 0.0
    summary = {
        "session": session_name,
        "output_dir": str(output_dir),
        "trajectory_csv": str(trajectory_path) if rows else None,
        "sample_count": len(rows),
        "duration_s": float(duration),
        "estimated_hz": float((len(rows) - 1) / duration) if duration > 0 and len(rows) > 1 else None,
        "stop_reason": stop_reason,
        "recorder_error": recorder_error,
    }
    (output_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    safe_print(json.dumps(summary, indent=2))
    return 0 if rows else 3


if __name__ == "__main__":
    raise SystemExit(main())
