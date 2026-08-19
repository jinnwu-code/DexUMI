#!/usr/bin/env python3
"""Serve live raw D405 RGB-D odometry poses over a small JSON-lines TCP API."""

from __future__ import annotations

import argparse
import json
import socketserver
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
WRIST_SCRIPTS = SCRIPT_DIR.parent
REPO_ROOT = SCRIPT_DIR.parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(WRIST_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(WRIST_SCRIPTS))

from project_runtime import conda_install_hint
from realsense_d405_camera import RealSenseD405Camera, list_devices, require_modules as require_camera_modules
from realsense_rgbd_odometry import (
    make_jacobian,
    make_o3d_intrinsic,
    make_rgbd_image,
    prepare_odometry_inputs,
    rotation_angle_deg,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", help="D405 serial number. Defaults to the first RealSense device.")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--odom-width", type=int, default=320)
    parser.add_argument("--odom-height", type=int, default=240)
    parser.add_argument("--method", choices=("hybrid", "color", "depth"), default="hybrid")
    parser.add_argument("--max-depth-m", type=float, default=1.0)
    parser.add_argument("--max-step-m", type=float, default=0.08)
    parser.add_argument("--max-step-deg", type=float, default=25.0)
    parser.add_argument("--warmup-frames", type=int, default=30)
    parser.add_argument("--frame-timeout-ms", type=int, default=3000)
    parser.add_argument("--max-timeout-reconnects", type=int, default=3)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5025)
    parser.add_argument("--quiet", action="store_true")
    return parser.parse_args()


def rigid_inverse(transform: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ transform[:3, 3]
    return result


def is_frame_timeout_error(exc: BaseException) -> bool:
    return "Frame didn't arrive" in str(exc)


@dataclass
class LatestPose:
    running: bool
    tracking_enabled: bool
    ready: bool
    frame_index: int
    timestamp_s: float
    capture_time: float
    success: bool
    rejected: bool
    step_translation_m: float
    step_rotation_deg: float
    pose: np.ndarray
    error: str | None = None

    def to_json(self) -> dict[str, Any]:
        return {
            "running": self.running,
            "tracking_enabled": self.tracking_enabled,
            "ready": self.ready,
            "frame_index": self.frame_index,
            "timestamp_s": self.timestamp_s,
            "capture_time": self.capture_time,
            "success": self.success,
            "rejected": self.rejected,
            "step_translation_m": self.step_translation_m,
            "step_rotation_deg": self.step_rotation_deg,
            "pose": self.pose.reshape(-1).astype(float).tolist(),
            "error": self.error,
        }


class RawD405OdometryService:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.cv2 = None
        self.o3d = None
        self.rs = None
        self.camera: RealSenseD405Camera | None = None
        self.stop_event = threading.Event()
        self.tracking_enabled = threading.Event()
        self.reset_requested = threading.Event()
        self.lock = threading.Lock()
        self.latest = LatestPose(
            running=False,
            tracking_enabled=False,
            ready=False,
            frame_index=-1,
            timestamp_s=0.0,
            capture_time=0.0,
            success=False,
            rejected=False,
            step_translation_m=0.0,
            step_rotation_deg=0.0,
            pose=np.eye(4, dtype=np.float64),
        )
        self.thread = threading.Thread(target=self._run, name="raw-d405-odometry", daemon=True)

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        self.thread.join(timeout=5.0)

    def command(self, payload: dict[str, Any]) -> dict[str, Any]:
        cmd = str(payload.get("cmd", "latest")).strip().lower()
        if cmd == "latest":
            return {"ok": True, "latest": self.get_latest()}
        if cmd in ("start", "resume"):
            self.tracking_enabled.set()
            if cmd == "start":
                self.reset_requested.set()
            return {"ok": True, "latest": self.get_latest()}
        if cmd == "reset":
            self.reset_requested.set()
            self.tracking_enabled.set()
            return {"ok": True, "latest": self.get_latest()}
        if cmd in ("pause", "end"):
            self.tracking_enabled.clear()
            return {"ok": True, "latest": self.get_latest()}
        if cmd == "stop":
            self.stop_event.set()
            return {"ok": True, "latest": self.get_latest()}
        return {"ok": False, "error": f"unknown command: {cmd}", "latest": self.get_latest()}

    def get_latest(self) -> dict[str, Any]:
        with self.lock:
            return self.latest.to_json()

    def _set_latest(self, latest: LatestPose) -> None:
        with self.lock:
            self.latest = latest

    def _stop_camera(self) -> None:
        if self.camera is None:
            return
        try:
            self.camera.stop()
        except Exception:
            pass
        self.camera = None

    def _start_camera_once(self, device_serial: str) -> None:
        if self.rs is None:
            raise RuntimeError("RealSense module is not initialized.")
        self._stop_camera()
        self.camera = RealSenseD405Camera(
            rs=self.rs,
            device_serial=device_serial,
            width=self.args.width,
            height=self.args.height,
            fps=self.args.fps,
        )
        self.camera.start()
        if not self.args.quiet:
            print(f"Raw D405 odometry using RealSense device: {device_serial}", flush=True)
        for _ in range(max(0, int(self.args.warmup_frames))):
            if self.stop_event.is_set():
                break
            self.camera.get_frame(timeout_ms=int(self.args.frame_timeout_ms))
        if not self.args.quiet:
            print(
                f"[INFO] connection successful: RealSense device {device_serial} "
                f"{self.args.width}x{self.args.height}@{self.args.fps}",
                flush=True,
            )

    def _start_camera_with_retries(self, device_serial: str, pose: np.ndarray, reason: str) -> None:
        max_reconnects = max(0, int(self.args.max_timeout_reconnects))
        for attempt in range(max_reconnects + 1):
            try:
                self._start_camera_once(device_serial)
                return
            except RuntimeError as exc:
                self._stop_camera()
                if not is_frame_timeout_error(exc) or attempt >= max_reconnects:
                    raise
                message = f"{reason}: frame timeout, reconnect {attempt + 1}/{max_reconnects}"
                self._set_latest(
                    LatestPose(
                        running=True,
                        tracking_enabled=self.tracking_enabled.is_set(),
                        ready=False,
                        frame_index=-1,
                        timestamp_s=0.0,
                        capture_time=0.0,
                        success=False,
                        rejected=False,
                        step_translation_m=0.0,
                        step_rotation_deg=0.0,
                        pose=pose.copy(),
                        error=message,
                    )
                )
                if not self.args.quiet:
                    print(f"[WARN] {message}: {exc}", flush=True)
                time.sleep(0.5)

    def _run(self) -> None:
        pose_world_from_camera = np.eye(4, dtype=np.float64)
        previous_rgbd = None
        intrinsic = None
        first_capture_time: float | None = None
        frame_index = -1
        try:
            self.cv2, self.rs = require_camera_modules()
            serials = list_devices(self.rs)
            if not serials:
                raise RuntimeError("No RealSense devices found.")
            device_serial = self.args.device or serials[0]
            self._start_camera_with_retries(device_serial, pose_world_from_camera, "startup")

            try:
                import open3d as o3d
            except ImportError as exc:
                raise RuntimeError(
                    "Missing RGB-D odometry dependencies. "
                    f"Import error: {exc}. "
                    f"{conda_install_hint('open3d')}"
                ) from exc
            self.o3d = o3d

            jacobian = make_jacobian(self.o3d, self.args.method)
            option = self.o3d.pipelines.odometry.OdometryOption()
            option.depth_diff_max = 0.03
            option.depth_min = 0.05
            option.depth_max = float(self.args.max_depth_m)

            while not self.stop_event.is_set():
                if self.camera is None:
                    self._start_camera_with_retries(device_serial, pose_world_from_camera, "runtime")
                    previous_rgbd = None
                try:
                    frame = self.camera.get_frame(timeout_ms=int(self.args.frame_timeout_ms))
                except RuntimeError as exc:
                    if not is_frame_timeout_error(exc):
                        raise
                    message = (
                        "runtime: frame timeout, reconnecting up to "
                        f"{max(0, int(self.args.max_timeout_reconnects))} times"
                    )
                    self._set_latest(
                        LatestPose(
                            running=True,
                            tracking_enabled=self.tracking_enabled.is_set(),
                            ready=False,
                            frame_index=frame_index,
                            timestamp_s=0.0,
                            capture_time=0.0,
                            success=False,
                            rejected=False,
                            step_translation_m=0.0,
                            step_rotation_deg=0.0,
                            pose=pose_world_from_camera.copy(),
                            error=message,
                        )
                    )
                    if not self.args.quiet:
                        print(f"[WARN] {message}: {exc}", flush=True)
                    self._start_camera_with_retries(device_serial, pose_world_from_camera, "runtime")
                    previous_rgbd = None
                    continue
                frame_index += 1
                if frame.depth_scale is None:
                    raise RuntimeError("RealSense depth scale is unavailable.")

                rgb_for_odom, depth_for_odom, intrinsics_for_odom, odom_width, odom_height = (
                    prepare_odometry_inputs(
                        self.cv2,
                        frame.rgb,
                        frame.depth,
                        frame.intrinsics,
                        self.args.odom_width,
                        self.args.odom_height,
                    )
                )
                if intrinsic is None:
                    intrinsic = make_o3d_intrinsic(self.o3d, intrinsics_for_odom, odom_width, odom_height)
                current_rgbd = make_rgbd_image(
                    self.o3d,
                    self.cv2,
                    rgb_for_odom,
                    depth_for_odom,
                    frame.depth_scale,
                    self.args.max_depth_m,
                )

                if self.reset_requested.is_set():
                    pose_world_from_camera = np.eye(4, dtype=np.float64)
                    previous_rgbd = current_rgbd
                    first_capture_time = frame.capture_time
                    self.reset_requested.clear()

                success = True
                rejected = False
                step_translation_m = 0.0
                step_rotation_deg = 0.0
                if self.tracking_enabled.is_set() and previous_rgbd is not None:
                    success, relative_prev_to_curr, _ = self.o3d.pipelines.odometry.compute_rgbd_odometry(
                        previous_rgbd,
                        current_rgbd,
                        intrinsic,
                        np.eye(4),
                        jacobian,
                        option,
                    )
                    if success:
                        step_translation_m = float(np.linalg.norm(relative_prev_to_curr[:3, 3]))
                        step_rotation_deg = rotation_angle_deg(relative_prev_to_curr)
                        if (
                            step_translation_m > float(self.args.max_step_m)
                            or step_rotation_deg > float(self.args.max_step_deg)
                        ):
                            success = False
                            rejected = True
                    if success:
                        pose_world_from_camera = pose_world_from_camera @ rigid_inverse(relative_prev_to_curr)
                elif self.tracking_enabled.is_set() and previous_rgbd is None:
                    first_capture_time = frame.capture_time

                if self.tracking_enabled.is_set():
                    previous_rgbd = current_rgbd
                else:
                    previous_rgbd = None

                if first_capture_time is None:
                    first_capture_time = frame.capture_time
                self._set_latest(
                    LatestPose(
                        running=True,
                        tracking_enabled=self.tracking_enabled.is_set(),
                        ready=True,
                        frame_index=frame_index,
                        timestamp_s=float(frame.capture_time - first_capture_time),
                        capture_time=float(frame.capture_time),
                        success=bool(success),
                        rejected=bool(rejected),
                        step_translation_m=step_translation_m,
                        step_rotation_deg=step_rotation_deg,
                        pose=pose_world_from_camera.copy(),
                    )
                )
        except BaseException as exc:
            self.stop_event.set()
            self._set_latest(
                LatestPose(
                    running=False,
                    tracking_enabled=self.tracking_enabled.is_set(),
                    ready=False,
                    frame_index=frame_index,
                    timestamp_s=0.0,
                    capture_time=0.0,
                    success=False,
                    rejected=False,
                    step_translation_m=0.0,
                    step_rotation_deg=0.0,
                    pose=pose_world_from_camera.copy(),
                    error=str(exc),
                )
            )
            if not self.args.quiet:
                print(f"[ERROR] Raw D405 odometry stopped: {exc}", file=sys.stderr, flush=True)
        finally:
            self._stop_camera()


class JsonLineHandler(socketserver.StreamRequestHandler):
    service: RawD405OdometryService

    def handle(self) -> None:
        while not self.service.stop_event.is_set():
            line = self.rfile.readline()
            if not line:
                break
            try:
                payload = json.loads(line.decode("utf-8"))
                response = self.service.command(payload)
            except Exception as exc:
                response = {"ok": False, "error": str(exc), "latest": self.service.get_latest()}
            self.wfile.write((json.dumps(response, separators=(",", ":")) + "\n").encode("utf-8"))


def make_server(host: str, port: int, service: RawD405OdometryService):
    class Handler(JsonLineHandler):
        pass

    class ReusableThreadingTCPServer(socketserver.ThreadingTCPServer):
        allow_reuse_address = True

    Handler.service = service
    server = ReusableThreadingTCPServer((host, port), Handler)
    server.daemon_threads = True
    server.timeout = 0.5
    return server


def main() -> int:
    args = parse_args()
    service = RawD405OdometryService(args)
    service.start()
    server = make_server(args.host, int(args.port), service)
    print(f"Serving raw D405 odometry JSON API on {args.host}:{args.port}", flush=True)
    try:
        while not service.stop_event.is_set():
            server.handle_request()
    except KeyboardInterrupt:
        print("\nStopping raw D405 odometry server.", flush=True)
    finally:
        service.stop_event.set()
        server.server_close()
        service.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
