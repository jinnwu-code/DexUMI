#!/usr/bin/env python3
"""Non-blocking live RGB-D odometry and hand-frame trace rendering."""

from __future__ import annotations

import csv
import json
import queue
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from apply_hand_camera_extrinsic import (
    euler_xyz_deg,
    load_extrinsic,
    rigid_inverse,
    rotation_vector_deg,
)
from realsense_rgbd_odometry import (
    make_jacobian,
    make_o3d_intrinsic,
    make_rgbd_image,
    pose_to_quaternion_wxyz,
    prepare_odometry_inputs,
    rotation_angle_deg,
)


@dataclass
class LiveFrame:
    frame_index: int
    capture_time: float
    receive_time: float
    rgb: np.ndarray
    depth: np.ndarray
    intrinsics: np.ndarray
    depth_scale_m: float


class LiveHandOdometry:
    """Track the newest submitted RGB-D frame without blocking capture."""

    def __init__(
        self,
        cv2,
        o3d,
        calibration_path: Path,
        output_dir: Path,
        odom_width: int = 320,
        odom_height: int = 240,
        max_depth_m: float = 1.0,
        max_step_m: float = 0.12,
        max_step_deg: float = 35.0,
        iphone_orientation_path: Path | None = None,
    ) -> None:
        self.cv2 = cv2
        self.o3d = o3d
        self.calibration_path = calibration_path.resolve()
        self.output_dir = output_dir.resolve()
        self.odom_width = odom_width
        self.odom_height = odom_height
        self.max_depth_m = max_depth_m
        self.max_step_m = max_step_m
        self.max_step_deg = max_step_deg
        self.iphone_orientation_path = (
            iphone_orientation_path.resolve() if iphone_orientation_path else None
        )

        self.calibration, self.camera_from_hand = load_extrinsic(
            self.calibration_path
        )
        self.initial_hand_from_world = rigid_inverse(self.camera_from_hand)
        self.frames: queue.Queue[LiveFrame] = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(
            target=self._run, name="live-hand-odometry", daemon=True
        )
        self.lock = threading.Lock()
        self.error: str | None = None
        self.submitted_count = 0
        self.dropped_count = 0
        self.rows: list[dict] = []
        self.camera_poses: list[np.ndarray] = []
        self.hand_poses: list[np.ndarray] = []
        self.started_at = 0.0
        self.finished_at = 0.0

        self.jacobian = make_jacobian(o3d, "hybrid")
        self.option = o3d.pipelines.odometry.OdometryOption()
        self.option.depth_diff_max = 0.03
        self.option.depth_min = 0.05
        self.option.depth_max = max_depth_m

    @staticmethod
    def _quat_wxyz_to_rotation(qw: float, qx: float, qy: float, qz: float) -> np.ndarray:
        quat = np.array([qw, qx, qy, qz], dtype=float)
        norm = float(np.linalg.norm(quat))
        if norm <= 0.0 or not np.isfinite(norm):
            return np.eye(3)
        w, x, y, z = quat / norm
        return np.array(
            [
                [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * z * w, 2 * x * z + 2 * y * w],
                [2 * x * y + 2 * z * w, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * x * w],
                [2 * x * z - 2 * y * w, 2 * y * z + 2 * x * w, 1 - 2 * x * x - 2 * y * y],
            ],
            dtype=float,
        )

    def _read_live_iphone_rotation(self) -> tuple[np.ndarray | None, str]:
        if self.iphone_orientation_path is None or not self.iphone_orientation_path.exists():
            return None, "D405"
        try:
            payload = json.loads(self.iphone_orientation_path.read_text(encoding="utf-8"))
            rotation = self._quat_wxyz_to_rotation(
                float(payload["relative_qw"]),
                float(payload["relative_qx"]),
                float(payload["relative_qy"]),
                float(payload["relative_qz"]),
            )
            age_ms = (time.monotonic() - float(payload.get("capture_time", time.monotonic()))) * 1000.0
            return rotation, f"iPhone angles age={age_ms:.0f} ms"
        except Exception:
            return None, "D405"

    def start(self) -> None:
        self.started_at = time.monotonic()
        self.thread.start()

    def submit(
        self,
        frame_index: int,
        capture_time: float,
        receive_time: float,
        rgb: np.ndarray,
        depth: np.ndarray,
        intrinsics: np.ndarray,
        depth_scale_m: float,
    ) -> None:
        item = LiveFrame(
            frame_index=frame_index,
            capture_time=capture_time,
            receive_time=receive_time,
            rgb=rgb,
            depth=depth,
            intrinsics=intrinsics,
            depth_scale_m=depth_scale_m,
        )
        self.submitted_count += 1
        if self.frames.full():
            try:
                self.frames.get_nowait()
                self.dropped_count += 1
            except queue.Empty:
                pass
        try:
            self.frames.put_nowait(item)
        except queue.Full:
            self.dropped_count += 1

    def stop(self, timeout: float = 30.0) -> None:
        self.stop_event.set()
        self.thread.join(timeout=timeout)
        self.finished_at = time.monotonic()
        if self.thread.is_alive() and self.error is None:
            self.error = "Live odometry worker did not stop before timeout."

    def _run(self) -> None:
        previous_rgbd = None
        intrinsic = None
        world_from_camera = np.eye(4, dtype=np.float64)
        first_capture_time: float | None = None
        try:
            while not self.stop_event.is_set():
                try:
                    frame = self.frames.get(timeout=0.1)
                except queue.Empty:
                    continue

                process_start = time.monotonic()
                (
                    rgb_small,
                    depth_small,
                    intrinsics_small,
                    width,
                    height,
                ) = prepare_odometry_inputs(
                    self.cv2,
                    frame.rgb,
                    frame.depth,
                    frame.intrinsics,
                    self.odom_width,
                    self.odom_height,
                )
                if intrinsic is None:
                    intrinsic = make_o3d_intrinsic(
                        self.o3d, intrinsics_small, width, height
                    )
                current_rgbd = make_rgbd_image(
                    self.o3d,
                    self.cv2,
                    rgb_small,
                    depth_small,
                    frame.depth_scale_m,
                    self.max_depth_m,
                )

                success = True
                step_translation_m = 0.0
                step_rotation_deg = 0.0
                if previous_rgbd is not None:
                    success, relative_prev_to_curr, _ = (
                        self.o3d.pipelines.odometry.compute_rgbd_odometry(
                            previous_rgbd,
                            current_rgbd,
                            intrinsic,
                            np.eye(4),
                            self.jacobian,
                            self.option,
                        )
                    )
                    if success:
                        step_translation_m = float(
                            np.linalg.norm(relative_prev_to_curr[:3, 3])
                        )
                        step_rotation_deg = rotation_angle_deg(
                            relative_prev_to_curr
                        )
                        if (
                            step_translation_m > self.max_step_m
                            or step_rotation_deg > self.max_step_deg
                        ):
                            success = False
                    if success:
                        world_from_camera = (
                            world_from_camera @ np.linalg.inv(relative_prev_to_curr)
                        )

                if first_capture_time is None:
                    first_capture_time = frame.capture_time
                world_from_hand = world_from_camera @ self.camera_from_hand
                initial_hand_from_hand = (
                    self.initial_hand_from_world @ world_from_hand
                )
                process_end = time.monotonic()
                row = {
                    "processed_index": len(self.rows),
                    "frame_index": frame.frame_index,
                    "timestamp_s": frame.capture_time - first_capture_time,
                    "capture_time": frame.capture_time,
                    "receive_time": frame.receive_time,
                    "success": bool(success),
                    "step_translation_m": step_translation_m,
                    "step_rotation_deg": step_rotation_deg,
                    "processing_ms": (process_end - process_start) * 1000.0,
                    "latency_ms": (process_end - frame.receive_time) * 1000.0,
                }
                with self.lock:
                    self.rows.append(row)
                    self.camera_poses.append(world_from_camera.copy())
                    self.hand_poses.append(initial_hand_from_hand.copy())
                previous_rgbd = current_rgbd
        except BaseException as exc:
            self.error = f"{type(exc).__name__}: {exc}"

    def snapshot(self) -> dict:
        with self.lock:
            rows = [dict(row) for row in self.rows]
            hand_poses = [pose.copy() for pose in self.hand_poses]
        elapsed = max(time.monotonic() - self.started_at, 1e-9)
        successes = sum(bool(row["success"]) for row in rows[1:])
        transitions = max(0, len(rows) - 1)
        return {
            "rows": rows,
            "hand_poses": hand_poses,
            "processed_count": len(rows),
            "tracking_hz": max(0, len(rows) - 1) / elapsed,
            "success_rate": successes / max(1, transitions),
            "submitted_count": self.submitted_count,
            "dropped_count": self.dropped_count,
            "error": self.error,
        }

    @staticmethod
    def _project(points: np.ndarray) -> np.ndarray:
        view = np.array(
            [
                [0.70710678, 0.0, -0.70710678],
                [-0.40824829, -0.81649658, -0.40824829],
            ],
            dtype=np.float64,
        )
        return points @ view.T

    def render(self, width: int = 720, height: int = 640) -> np.ndarray:
        canvas = np.full((height, width, 3), (25, 27, 31), dtype=np.uint8)
        state = self.snapshot()
        poses = state["hand_poses"]
        title_color = (245, 245, 245)
        self.cv2.putText(
            canvas,
            "LIVE HAND-FRAME 3D TRACE",
            (22, 34),
            self.cv2.FONT_HERSHEY_SIMPLEX,
            0.78,
            title_color,
            2,
            self.cv2.LINE_AA,
        )
        if state["error"]:
            self.cv2.putText(
                canvas,
                f"TRACKER ERROR: {state['error'][:65]}",
                (22, 72),
                self.cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (70, 70, 255),
                2,
                self.cv2.LINE_AA,
            )
            return canvas
        if not poses:
            self.cv2.putText(
                canvas,
                "Waiting for the first live pose...",
                (22, 76),
                self.cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (0, 220, 255),
                2,
                self.cv2.LINE_AA,
            )
            return canvas

        xyz = np.stack([pose[:3, 3] for pose in poses], axis=0)
        current_pose = poses[-1].copy()
        orientation_source = "D405"
        iphone_rotation, orientation_source = self._read_live_iphone_rotation()
        if iphone_rotation is not None:
            current_pose[:3, :3] = iphone_rotation
        axis_length = 0.035
        axis_points = np.stack(
            [
                current_pose[:3, 3],
                current_pose[:3, 3]
                + current_pose[:3, :3][:, 0] * axis_length,
                current_pose[:3, 3]
                + current_pose[:3, :3][:, 1] * axis_length,
                current_pose[:3, 3]
                + current_pose[:3, :3][:, 2] * axis_length,
                np.zeros(3),
            ],
            axis=0,
        )
        projected_all = self._project(np.vstack([xyz, axis_points]))
        projected_path = projected_all[: len(xyz)]
        projected_axes = projected_all[len(xyz) : len(xyz) + 4]
        lower = projected_all.min(axis=0)
        upper = projected_all.max(axis=0)
        center = (lower + upper) * 0.5
        span = np.maximum(upper - lower, 0.12)
        plot_left, plot_top = 35, 100
        plot_width, plot_height = width - 70, height - 185
        scale = min(plot_width / span[0], plot_height / span[1]) * 0.82

        def pixel(point: np.ndarray) -> tuple[int, int]:
            return (
                int(plot_left + plot_width * 0.5 + (point[0] - center[0]) * scale),
                int(plot_top + plot_height * 0.5 + (point[1] - center[1]) * scale),
            )

        self.cv2.rectangle(
            canvas,
            (plot_left, plot_top),
            (plot_left + plot_width, plot_top + plot_height),
            (65, 68, 75),
            1,
        )
        if len(projected_path) > 1:
            polyline = np.asarray(
                [pixel(point) for point in projected_path], dtype=np.int32
            ).reshape(-1, 1, 2)
            self.cv2.polylines(
                canvas, [polyline], False, (235, 170, 70), 3, self.cv2.LINE_AA
            )
        start_pixel = pixel(projected_path[0])
        current_pixel = pixel(projected_path[-1])
        self.cv2.circle(canvas, start_pixel, 6, (50, 210, 80), -1, self.cv2.LINE_AA)
        self.cv2.circle(canvas, current_pixel, 7, (40, 150, 255), -1, self.cv2.LINE_AA)

        axis_colors = [(0, 0, 255), (0, 255, 0), (255, 0, 0)]
        axis_names = ["X", "Y", "Z"]
        origin_pixel = pixel(projected_axes[0])
        for index, (color, name) in enumerate(zip(axis_colors, axis_names), start=1):
            endpoint = pixel(projected_axes[index])
            self.cv2.arrowedLine(
                canvas,
                origin_pixel,
                endpoint,
                color,
                3,
                self.cv2.LINE_AA,
                tipLength=0.22,
            )
            self.cv2.putText(
                canvas,
                name,
                (endpoint[0] + 4, endpoint[1] - 4),
                self.cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                color,
                2,
                self.cv2.LINE_AA,
            )

        row = state["rows"][-1]
        xyz_now = current_pose[:3, 3]
        rotvec_now = rotation_vector_deg(current_pose[:3, :3])
        status_color = (70, 220, 90) if row["success"] else (70, 70, 255)
        self.cv2.putText(
            canvas,
            (
                f"{'TRACKING' if row['success'] else 'ODOMETRY FAILED - HOLD/MOVE SLOWLY'}  "
                f"{state['tracking_hz']:.1f} Hz  latency {row['latency_ms']:.0f} ms"
            ),
            (22, height - 58),
            self.cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            status_color,
            2,
            self.cv2.LINE_AA,
        )
        self.cv2.putText(
            canvas,
            (
                f"hand xyz=({xyz_now[0]:+.3f}, {xyz_now[1]:+.3f}, {xyz_now[2]:+.3f}) m  "
                f"rotvec=({rotvec_now[0]:+.1f}, {rotvec_now[1]:+.1f}, {rotvec_now[2]:+.1f}) deg  "
                f"poses={state['processed_count']} drops={state['dropped_count']}  orient={orientation_source}"
            ),
            (22, height - 25),
            self.cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (220, 220, 220),
            1,
            self.cv2.LINE_AA,
        )
        return canvas

    @staticmethod
    def _write_pose_csv(
        path: Path, rows: list[dict], poses: list[np.ndarray], tracked_frame: str
    ) -> None:
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(
                [
                    "processed_index",
                    "frame_index",
                    "timestamp_s",
                    "capture_time",
                    "receive_time",
                    "success",
                    "step_translation_m",
                    "step_rotation_deg",
                    "processing_ms",
                    "latency_ms",
                    "tracked_frame",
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
                    *[f"pose_{index}" for index in range(16)],
                ]
            )
            for row, pose in zip(rows, poses):
                qw, qx, qy, qz = pose_to_quaternion_wxyz(pose)
                rx_deg, ry_deg, rz_deg = rotation_vector_deg(pose[:3, :3])
                roll_deg, pitch_deg, yaw_deg = euler_xyz_deg(pose[:3, :3])
                writer.writerow(
                    [
                        row["processed_index"],
                        row["frame_index"],
                        row["timestamp_s"],
                        row["capture_time"],
                        row["receive_time"],
                        row["success"],
                        row["step_translation_m"],
                        row["step_rotation_deg"],
                        row["processing_ms"],
                        row["latency_ms"],
                        tracked_frame,
                        pose[0, 3],
                        pose[1, 3],
                        pose[2, 3],
                        qw,
                        qx,
                        qy,
                        qz,
                        rx_deg,
                        ry_deg,
                        rz_deg,
                        roll_deg,
                        pitch_deg,
                        yaw_deg,
                        *pose.reshape(-1),
                    ]
                )

    def save(self) -> dict:
        with self.lock:
            rows = [dict(row) for row in self.rows]
            camera_poses = [pose.copy() for pose in self.camera_poses]
            hand_poses = [pose.copy() for pose in self.hand_poses]
        self.output_dir.mkdir(parents=True, exist_ok=True)
        if rows:
            self._write_pose_csv(
                self.output_dir / "camera_trajectory.csv",
                rows,
                camera_poses,
                "camera",
            )
            self._write_pose_csv(
                self.output_dir / "hand_trajectory.csv", rows, hand_poses, "hand"
            )
            np.save(self.output_dir / "camera_poses.npy", np.stack(camera_poses))
            np.save(self.output_dir / "hand_poses.npy", np.stack(hand_poses))
        transitions = rows[1:] if len(rows) > 1 else []
        successes = sum(bool(row["success"]) for row in transitions)
        summary = {
            "role": "low-latency live preview; final offline trajectory remains authoritative",
            "processed_pose_count": len(rows),
            "submitted_frame_count": self.submitted_count,
            "newest_frame_queue_drops": self.dropped_count,
            "success_rate_excluding_origin": successes / max(1, len(transitions)),
            "mean_processing_ms": float(
                np.mean([row["processing_ms"] for row in rows])
            )
            if rows
            else None,
            "mean_latency_ms": float(np.mean([row["latency_ms"] for row in rows]))
            if rows
            else None,
            "calibration_file": str(self.calibration_path),
            "calibration_provisional": bool(
                self.calibration.get("provisional", False)
            ),
            "worker_error": self.error,
        }
        (self.output_dir / "summary.json").write_text(
            json.dumps(summary, indent=2) + "\n", encoding="utf-8"
        )
        return summary
