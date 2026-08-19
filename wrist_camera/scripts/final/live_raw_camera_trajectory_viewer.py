#!/usr/bin/env python3
"""Live 3D viewer for raw D405 odometry poses served over JSON lines."""

from __future__ import annotations

import argparse
import csv
import json
import socket
import time
from datetime import datetime
from pathlib import Path

import numpy as np


DEXUMI_ROOT = Path("/home/jinnn/DexUMI")
DEFAULT_OUTPUT_CSV = (
    DEXUMI_ROOT
    / "wrist_camera"
    / "captures"
    / "live_raw_camera_trajectory"
    / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_trajectory.csv")
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5025)
    parser.add_argument("--poll-hz", type=float, default=30.0)
    parser.add_argument("--axis-size", type=float, default=0.05)
    parser.add_argument("--origin-axis-size", type=float, default=0.08)
    parser.add_argument("--max-visible-points", type=int, default=5000)
    parser.add_argument("--no-reset", action="store_true", help="Resume tracking without resetting the odometry origin.")
    parser.add_argument("--no-save", action="store_true", help="Do not save the viewed trajectory on exit.")
    parser.add_argument("--output-csv", type=Path, default=DEFAULT_OUTPUT_CSV)
    return parser.parse_args()


class RawOdomClient:
    def __init__(self, host: str, port: int, timeout_s: float = 2.0) -> None:
        self.host = host
        self.port = int(port)
        self.timeout_s = float(timeout_s)
        self.sock: socket.socket | None = None
        self.file = None

    def close(self) -> None:
        if self.file is not None:
            try:
                self.file.close()
            except OSError:
                pass
            self.file = None
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def connect(self) -> None:
        self.close()
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
        self.sock.settimeout(self.timeout_s)
        self.file = self.sock.makefile("rwb")

    def request(self, cmd: str) -> dict:
        if self.file is None:
            self.connect()
        assert self.file is not None
        try:
            self.file.write((json.dumps({"cmd": cmd}) + "\n").encode("utf-8"))
            self.file.flush()
            line = self.file.readline()
            if not line:
                raise OSError("raw odometry server closed the connection")
            return json.loads(line.decode("utf-8"))
        except (OSError, json.JSONDecodeError):
            self.close()
            raise


def update_line_set(o3d, line_set, points: list[np.ndarray], max_visible_points: int) -> None:
    visible = points[-max_visible_points:] if max_visible_points > 0 else points
    xyz = np.asarray(visible, dtype=np.float64).reshape(-1, 3)
    line_set.points = o3d.utility.Vector3dVector(xyz)
    if len(xyz) > 1:
        lines = np.column_stack((np.arange(len(xyz) - 1), np.arange(1, len(xyz)))).astype(np.int32)
        colors = np.tile(np.asarray([[0.1, 0.7, 1.0]], dtype=np.float64), (len(lines), 1))
    else:
        lines = np.empty((0, 2), dtype=np.int32)
        colors = np.empty((0, 3), dtype=np.float64)
    line_set.lines = o3d.utility.Vector2iVector(lines)
    line_set.colors = o3d.utility.Vector3dVector(colors)


def save_rows(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def latest_pose(response: dict) -> dict | None:
    if not response.get("ok"):
        return None
    latest = response.get("latest")
    return latest if isinstance(latest, dict) else None


def main() -> int:
    args = parse_args()
    import open3d as o3d

    client = RawOdomClient(args.host, args.port)
    rows: list[dict] = []
    points: list[np.ndarray] = []
    last_frame_index = None
    camera_frame_pose = np.eye(4, dtype=np.float64)

    try:
        client.connect()
        start_cmd = "resume" if args.no_reset else "reset"
        client.request(start_cmd)
        print(f"Connected to raw odometry server at {args.host}:{args.port}; command={start_cmd}")
    except OSError as exc:
        print(f"Could not connect to raw odometry server at {args.host}:{args.port}: {exc}")
        return 2

    vis = o3d.visualization.Visualizer()
    if not vis.create_window("Raw D405 Odometry Trajectory", width=1200, height=850):
        print("Open3D could not create a visualization window.")
        return 3

    line_set = o3d.geometry.LineSet()
    origin_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=float(args.origin_axis_size))
    camera_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=float(args.axis_size))
    vis.add_geometry(origin_frame)
    vis.add_geometry(line_set)
    vis.add_geometry(camera_frame)
    render_option = vis.get_render_option()
    render_option.background_color = np.asarray([0.02, 0.02, 0.02], dtype=np.float64)
    render_option.line_width = 3.0

    print("Viewing raw D405 odometry. Close the Open3D window or press Ctrl+C to stop.")
    next_poll = 0.0
    last_status = 0.0
    try:
        while True:
            if not vis.poll_events():
                break
            now = time.perf_counter()
            if now < next_poll:
                vis.update_renderer()
                time.sleep(min(next_poll - now, 0.01))
                continue
            next_poll = now + 1.0 / max(float(args.poll_hz), 1.0)

            try:
                latest = latest_pose(client.request("latest"))
            except OSError:
                time.sleep(0.2)
                continue
            if latest is None or not latest.get("ready", False):
                if now - last_status > 1.0:
                    print("Waiting for raw odometry pose...")
                    last_status = now
                continue

            frame_index = int(latest.get("frame_index", -1))
            if frame_index == last_frame_index:
                vis.update_renderer()
                continue
            last_frame_index = frame_index

            pose = np.asarray(latest["pose"], dtype=np.float64).reshape(4, 4)
            points.append(pose[:3, 3].copy())
            rows.append(
                {
                    "frame_index": frame_index,
                    "timestamp_s": float(latest.get("timestamp_s", 0.0)),
                    "capture_time": float(latest.get("capture_time", 0.0)),
                    "success": bool(latest.get("success", False)),
                    "rejected": bool(latest.get("rejected", False)),
                    "step_translation_m": float(latest.get("step_translation_m", 0.0)),
                    "step_rotation_deg": float(latest.get("step_rotation_deg", 0.0)),
                    **{f"pose_{i}": float(v) for i, v in enumerate(pose.reshape(-1))},
                    "tx_m": float(pose[0, 3]),
                    "ty_m": float(pose[1, 3]),
                    "tz_m": float(pose[2, 3]),
                }
            )
            update_line_set(o3d, line_set, points, int(args.max_visible_points))
            delta = pose @ np.linalg.inv(camera_frame_pose)
            camera_frame.transform(delta)
            camera_frame_pose = pose
            vis.update_geometry(line_set)
            vis.update_geometry(camera_frame)
            vis.update_renderer()

            if now - last_status > 1.0:
                xyz = pose[:3, 3]
                print(
                    f"frame={frame_index} points={len(points)} "
                    f"xyz=({xyz[0]:.4f}, {xyz[1]:.4f}, {xyz[2]:.4f}) "
                    f"success={bool(latest.get('success', False))}"
                )
                last_status = now
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        vis.destroy_window()
        client.close()

    if not args.no_save:
        save_rows(Path(args.output_csv).expanduser().resolve(), rows)
        if rows:
            print(f"Saved viewed trajectory: {Path(args.output_csv).expanduser().resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
