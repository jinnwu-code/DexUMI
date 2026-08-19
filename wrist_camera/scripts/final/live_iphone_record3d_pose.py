#!/usr/bin/env python3
"""Serve the latest Record3D iPhone pose over a JSON-lines TCP API."""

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

SCRIPTS_DIR = Path(__file__).resolve().parent.parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from record_iphone_pose_session import pose_matrix_from_record3d


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device-index", type=int, default=0)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5025)
    parser.add_argument("--max-step-m", type=float, default=0.20)
    parser.add_argument("--max-step-deg", type=float, default=45.0)
    parser.add_argument("--quiet", action="store_true")
    return parser.parse_args()


def rigid_inverse(transform: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ transform[:3, 3]
    return result


def rotation_angle_deg(transform: np.ndarray) -> float:
    cosine = float(np.clip((np.trace(transform[:3, :3]) - 1.0) * 0.5, -1.0, 1.0))
    return float(np.rad2deg(np.arccos(cosine)))


@dataclass
class LatestPose:
    device_connected: bool = False
    streaming: bool = False
    running: bool = False
    ready: bool = False
    frame_index: int = -1
    capture_time_monotonic: float = 0.0
    success: bool = False
    rejected: bool = False
    step_translation_m: float = 0.0
    step_rotation_deg: float = 0.0
    absolute_pose: np.ndarray | None = None
    relative_pose: np.ndarray | None = None
    reference_frame_index: int = -1
    error: str | None = None

    def to_json(self) -> dict[str, Any]:
        absolute = np.eye(4) if self.absolute_pose is None else self.absolute_pose
        relative = np.eye(4) if self.relative_pose is None else self.relative_pose
        return {
            "device_connected": self.device_connected,
            "streaming": self.streaming,
            "running": self.running,
            "tracking_enabled": self.streaming,
            "ready": self.ready,
            "frame_index": self.frame_index,
            "capture_time": self.capture_time_monotonic,
            "capture_time_monotonic": self.capture_time_monotonic,
            "timestamp_s": self.capture_time_monotonic,
            "success": self.success,
            "rejected": self.rejected,
            "step_translation_m": self.step_translation_m,
            "step_rotation_deg": self.step_rotation_deg,
            "absolute_pose": absolute.reshape(-1).astype(float).tolist(),
            "relative_pose": relative.reshape(-1).astype(float).tolist(),
            "pose": relative.reshape(-1).astype(float).tolist(),
            "reference_frame_index": self.reference_frame_index,
            "pose_reference_frame": "record3d_arkit_world",
            "tracked_body_frame": "iphone_camera",
            "error": self.error,
        }


class IPhonePoseService:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.latest = LatestPose()
        self.reference_pose: np.ndarray | None = None
        self.reference_frame_index = -1
        self.stream = None
        self.thread = threading.Thread(target=self._run, name="record3d-iphone-pose", daemon=True)

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        if self.stream is not None:
            try:
                self.stream.disconnect()
            except Exception:
                pass
        self.thread.join(timeout=5.0)

    def get_latest(self) -> dict[str, Any]:
        with self.lock:
            return self.latest.to_json()

    def command(self, payload: dict[str, Any]) -> dict[str, Any]:
        cmd = str(payload.get("cmd", "latest")).strip().lower()
        if cmd == "latest":
            return {"ok": True, "latest": self.get_latest()}
        if cmd in {"reset", "start"}:
            with self.lock:
                if not self.latest.ready or self.latest.absolute_pose is None:
                    return {"ok": False, "error": "No valid iPhone pose is available yet."}
                self.reference_pose = self.latest.absolute_pose.copy()
                self.reference_frame_index = self.latest.frame_index
                self.latest.relative_pose = np.eye(4, dtype=np.float64)
                self.latest.reference_frame_index = self.reference_frame_index
                latest = self.latest.to_json()
            return {"ok": True, "latest": latest}
        if cmd in {"pause", "end", "resume"}:
            return {"ok": True, "latest": self.get_latest()}
        if cmd == "stop":
            self.stop_event.set()
            return {"ok": True, "latest": self.get_latest()}
        return {"ok": False, "error": f"unknown command: {cmd}", "latest": self.get_latest()}

    def _set_error(self, error: str) -> None:
        with self.lock:
            self.latest.device_connected = False
            self.latest.streaming = False
            self.latest.running = False
            self.latest.ready = False
            self.latest.success = False
            self.latest.error = error

    def _run(self) -> None:
        try:
            from record3d import Record3DStream

            devices = Record3DStream.get_connected_devices()
            if not devices:
                raise RuntimeError(
                    "No Record3D device is visible. Unlock the iPhone, trust this computer, "
                    "open Record3D, and enable USB streaming."
                )
            if self.args.device_index < 0 or self.args.device_index >= len(devices):
                raise RuntimeError(f"--device-index {self.args.device_index} is out of range for {len(devices)} devices.")

            frame_event = threading.Event()
            stream_stopped = threading.Event()
            self.stream = Record3DStream()
            self.stream.on_new_frame = frame_event.set
            self.stream.on_stream_stopped = stream_stopped.set
            self.stream.connect(devices[self.args.device_index])
            with self.lock:
                self.latest.device_connected = True
                self.latest.running = True
            if not self.args.quiet:
                print(f"Connected to Record3D device index {self.args.device_index}.", flush=True)
                print(
                    "[Record3D] WAITING FOR FRAMES: enable USB Streaming Mode and press Record on the iPhone.",
                    flush=True,
                )

            previous_pose: np.ndarray | None = None
            frame_index = -1
            stream_start = 0.0
            last_status_print = 0.0
            while not self.stop_event.is_set() and not stream_stopped.is_set():
                if not frame_event.wait(timeout=1.0):
                    now = time.monotonic()
                    with self.lock:
                        self.latest.streaming = False
                        self.latest.ready = False
                    if not self.args.quiet and now - last_status_print >= 5.0:
                        print(
                            "[Record3D] WAITING FOR FRAMES: phone connected, but no pose data received. "
                            "Keep Record3D foregrounded and press Record.",
                            flush=True,
                        )
                        last_status_print = now
                    continue
                frame_event.clear()
                frame_index += 1
                drain_error = None
                try:
                    self.stream.get_rgb_frame()
                    self.stream.get_depth_frame()
                except Exception as exc:
                    drain_error = f"{type(exc).__name__}: {exc}"
                capture_time = time.monotonic()
                if stream_start == 0.0:
                    stream_start = capture_time
                camera_pose = self.stream.get_camera_pose()
                if camera_pose is None:
                    pose_error = "RGBD frame received, but Record3D camera pose is unavailable."
                    if drain_error:
                        pose_error += f" RGBD read error: {drain_error}"
                    with self.lock:
                        self.latest = LatestPose(
                            device_connected=True,
                            streaming=True,
                            running=True,
                            ready=False,
                            frame_index=frame_index,
                            capture_time_monotonic=capture_time,
                            error=pose_error,
                        )
                    if not self.args.quiet and capture_time - last_status_print >= 2.0:
                        print(
                            f"[Record3D] RGBD RECEIVED frame={frame_index}, but ARKit pose is unavailable. "
                            "Use a rear LiDAR/odometry mode on a supported iPhone.",
                            flush=True,
                        )
                        last_status_print = capture_time
                    continue
                absolute_pose = pose_matrix_from_record3d(camera_pose)
                step_m = 0.0
                step_deg = 0.0
                rejected = False
                if previous_pose is not None:
                    step = rigid_inverse(previous_pose) @ absolute_pose
                    step_m = float(np.linalg.norm(step[:3, 3]))
                    step_deg = rotation_angle_deg(step)
                    rejected = step_m > float(self.args.max_step_m) or step_deg > float(self.args.max_step_deg)
                previous_pose = absolute_pose

                with self.lock:
                    if self.reference_pose is None:
                        self.reference_pose = absolute_pose.copy()
                        self.reference_frame_index = frame_index
                    relative_pose = rigid_inverse(self.reference_pose) @ absolute_pose
                    self.latest = LatestPose(
                        device_connected=True,
                        streaming=True,
                        running=True,
                        ready=True,
                        frame_index=frame_index,
                        capture_time_monotonic=capture_time,
                        success=not rejected,
                        rejected=rejected,
                        step_translation_m=step_m,
                        step_rotation_deg=step_deg,
                        absolute_pose=absolute_pose,
                        relative_pose=relative_pose,
                        reference_frame_index=self.reference_frame_index,
                    )
                if not self.args.quiet and (frame_index < 3 or capture_time - last_status_print >= 2.0):
                    xyz = absolute_pose[:3, 3]
                    elapsed = max(capture_time - stream_start, 1e-6)
                    fps = frame_index / elapsed if frame_index > 0 else 0.0
                    drain_status = f" drain_error={drain_error}" if drain_error else ""
                    print(
                        f"[Record3D] STREAMING frame={frame_index} fps={fps:.1f} "
                        f"xyz=({xyz[0]:+.4f}, {xyz[1]:+.4f}, {xyz[2]:+.4f}) m "
                        f"success={not rejected}{drain_status}",
                        flush=True,
                    )
                    last_status_print = capture_time
            if stream_stopped.is_set() and not self.stop_event.is_set():
                raise RuntimeError("Record3D stream stopped.")
        except BaseException as exc:
            self._set_error(f"{type(exc).__name__}: {exc}")
            print(f"[ERROR] iPhone pose service stopped: {exc}", file=sys.stderr, flush=True)


class JsonLineHandler(socketserver.StreamRequestHandler):
    service: IPhonePoseService

    def handle(self) -> None:
        while not self.service.stop_event.is_set():
            line = self.rfile.readline()
            if not line:
                break
            try:
                response = self.service.command(json.loads(line.decode("utf-8")))
            except Exception as exc:
                response = {"ok": False, "error": str(exc), "latest": self.service.get_latest()}
            self.wfile.write((json.dumps(response, separators=(",", ":")) + "\n").encode("utf-8"))


def make_server(host: str, port: int, service: IPhonePoseService):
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
    service = IPhonePoseService(args)
    service.start()
    server = make_server(args.host, args.port, service)
    print(f"Serving Record3D iPhone poses on {args.host}:{args.port}", flush=True)
    try:
        while not service.stop_event.is_set():
            server.handle_request()
    except KeyboardInterrupt:
        print("\nStopping iPhone pose service.", flush=True)
    finally:
        service.stop_event.set()
        server.server_close()
        service.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
