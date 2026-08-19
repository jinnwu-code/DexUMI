#!/usr/bin/env python3
"""Verify Record3D USB streaming and log an iPhone ARKit pose trajectory.

This is the first bring-up step for reproducing DexUMI's iPhone tracking path.
It does not yet synchronize the iPhone with the D405 or finger encoders.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="List connected Record3D iOS devices.")
    parser.add_argument("--device-index", type=int, default=0, help="Connected-device index.")
    parser.add_argument("--frames", type=int, default=900, help="Maximum frames to record.")
    parser.add_argument("--duration-s", type=float, default=0.0, help="Optional duration limit.")
    parser.add_argument("--preview", action="store_true", help="Show the streamed iPhone image.")
    parser.add_argument(
        "--latency-ms",
        type=float,
        default=143.0,
        help="Estimated receive-to-capture latency used by upstream DexUMI.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("wrist_camera/captures/iphone_record3d"),
    )
    return parser.parse_args()


def require_modules():
    try:
        import cv2
        from record3d import Record3DStream
    except ImportError as exc:
        raise SystemExit(
            "Record3D dependencies are missing. Activate jinn-dexumi and run:\n"
            "  python -m pip install record3d==1.4.1\n"
            "On Windows, also install the Apple/iTunes mobile-device USB driver."
        ) from exc
    return cv2, Record3DStream


def quaternion_to_rotation(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        raise ValueError("Record3D returned a zero-length camera quaternion.")
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def list_devices(Record3DStream):
    devices = Record3DStream.get_connected_devices()
    if not devices:
        print("No Record3D devices found.")
        print("Unlock the iPhone, trust this computer, enable USB Streaming Mode, and press Record.")
        return devices
    for index, device in enumerate(devices):
        print(f"[{index}] product_id={device.product_id} udid={device.udid}")
    return devices


def pose_row(frame_index: int, pose, receive_ns: int, latency_ms: float) -> dict:
    qx, qy, qz, qw = float(pose.qx), float(pose.qy), float(pose.qz), float(pose.qw)
    tx, ty, tz = float(pose.tx), float(pose.ty), float(pose.tz)
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = quaternion_to_rotation(qx, qy, qz, qw)
    transform[:3, 3] = [tx, ty, tz]
    row = {
        "frame_index": frame_index,
        "unix_time_ns": time.time_ns(),
        "receive_monotonic_ns": receive_ns,
        "estimated_capture_monotonic_ns": receive_ns - int(latency_ms * 1e6),
        "qx": qx,
        "qy": qy,
        "qz": qz,
        "qw": qw,
        "tx_m": tx,
        "ty_m": ty,
        "tz_m": tz,
    }
    for row_index in range(4):
        for column_index in range(4):
            row[f"pose_m{row_index}{column_index}"] = transform[row_index, column_index]
    return row


def main() -> int:
    args = parse_args()
    cv2, Record3DStream = require_modules()
    devices = list_devices(Record3DStream)
    if args.list:
        return 0 if devices else 1
    if not devices:
        return 1
    if args.device_index < 0 or args.device_index >= len(devices):
        raise SystemExit(f"--device-index must be between 0 and {len(devices) - 1}.")

    new_frame = threading.Event()
    stopped = threading.Event()
    session = Record3DStream()
    session.on_new_frame = new_frame.set
    session.on_stream_stopped = stopped.set
    selected = devices[args.device_index]
    session.connect(selected)

    output_dir = args.output_dir / datetime.now().strftime("iphone_%Y%m%d_%H%M%S")
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / "iphone_pose.csv"
    rows: list[dict] = []
    start_ns = time.monotonic_ns()
    true_depth_type = 0
    print(f"Connected to Record3D device [{args.device_index}] {selected.udid}")
    print("Waiting for frames. In Record3D, USB Streaming Mode must be enabled and Record active.")
    print("Press Q in the preview or Ctrl+C to stop.")

    try:
        for frame_index in range(args.frames):
            if args.duration_s > 0 and (time.monotonic_ns() - start_ns) / 1e9 >= args.duration_s:
                break
            if not new_frame.wait(timeout=5.0):
                if stopped.is_set():
                    print("Record3D reported that streaming stopped.")
                    break
                print("Still waiting for a Record3D frame...")
                continue
            new_frame.clear()
            receive_ns = time.monotonic_ns()
            rgb = session.get_rgb_frame()
            if rgb is None:
                continue
            pose = session.get_camera_pose()
            row = pose_row(frame_index, pose, receive_ns, args.latency_ms)
            rows.append(row)

            if frame_index % 15 == 0:
                print(
                    f"frame={frame_index} xyz_m="
                    f"{row['tx_m']:+.4f},{row['ty_m']:+.4f},{row['tz_m']:+.4f}"
                )
            if args.preview:
                view = np.asarray(rgb)
                if session.get_device_type() == true_depth_type:
                    view = cv2.flip(view, 1)
                view = cv2.cvtColor(view, cv2.COLOR_RGB2BGR)
                cv2.putText(
                    view,
                    f"XYZ m: {row['tx_m']:+.3f} {row['ty_m']:+.3f} {row['tz_m']:+.3f}",
                    (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("DexUMI iPhone Record3D Pose Probe", view)
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        cv2.destroyAllWindows()

    if rows:
        with csv_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    metadata = {
        "created_local": datetime.now().astimezone().isoformat(),
        "device_index": args.device_index,
        "product_id": selected.product_id,
        "udid": selected.udid,
        "frames": len(rows),
        "latency_ms": args.latency_ms,
        "pose_csv": str(csv_path),
        "note": "Raw Record3D/ARKit camera pose. D405/encoder synchronization is not included yet.",
    }
    (output_dir / "session_info.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    if rows:
        print(f"Saved iPhone pose trajectory: {csv_path}")
        return 0
    print("No iPhone pose frames were received.")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
