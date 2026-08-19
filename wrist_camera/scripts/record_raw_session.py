#!/usr/bin/env python3
"""Record a LeRobot-style raw session from D405 RGB-D and optional encoders.

The session layout mirrors the important LeRobot v3 ideas:
videos for image observations, Parquet/CSV tables for timestamped signals, and
metadata that describes features and episode boundaries.
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from realsense_d405_camera import RealSenseD405Camera, list_devices, require_modules


CHANNEL_RE = re.compile(r"\bCH([0-7])_raw=(-?\d+)\b")
STATUS_RE = re.compile(r"\bSTATUS=0x([0-9A-Fa-f]{2})\b")

VIDEO_KEY = "observation.images.wrist"
DEPTH_KEY = "observation.depth.wrist"
STATE_KEY = "observation.state"
RAW_STATE_KEY = "observation.state.raw_encoder"
PREVIEW_WINDOW = "DexUMI Primary Wrist Observation - D405 RGB"
LIVE_TRACE_WINDOW = "D405 Live Hand-Frame 3D Trace"


@dataclass
class EncoderSample:
    sample_index: int
    unix_time_ns: int
    monotonic_time_ns: int
    source_line: str
    status_hex: str
    raw: list[int]
    scaled: list[Optional[int]]


class EncoderRecorder:
    def __init__(
        self,
        port: str,
        baud: int,
        calibration: Optional[dict],
        channels: list[int],
        timeout: float = 0.05,
    ) -> None:
        self.port = port
        self.baud = baud
        self.calibration = calibration
        self.channels = channels
        self.timeout = timeout
        self.samples: list[EncoderSample] = []
        self.error: Optional[str] = None
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._serial_ref = None

    def start(self) -> None:
        self._thread = threading.Thread(
            target=self._run, name="encoder-recorder", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._serial_ref is not None:
            try:
                self._serial_ref.cancel_read()
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _run(self) -> None:
        try:
            import serial
        except ImportError:
            self.error = "pyserial is not installed."
            return

        try:
            with serial.Serial(self.port, self.baud, timeout=self.timeout) as ser:
                self._serial_ref = ser
                time.sleep(0.5)
                ser.reset_input_buffer()
                while not self._stop_event.is_set():
                    data = ser.readline()
                    if not data:
                        continue
                    unix_time_ns = time.time_ns()
                    monotonic_time_ns = time.monotonic_ns()
                    line = data.decode(errors="replace").strip()
                    raw = parse_encoder_line(line)
                    if raw is None:
                        continue
                    status_match = STATUS_RE.search(line)
                    scaled = scale_encoder_values(
                        raw, self.calibration, self.channels
                    )
                    self.samples.append(
                        EncoderSample(
                            sample_index=len(self.samples),
                            unix_time_ns=unix_time_ns,
                            monotonic_time_ns=monotonic_time_ns,
                            source_line=line,
                            status_hex=(
                                status_match.group(1).upper()
                                if status_match
                                else ""
                            ),
                            raw=raw,
                            scaled=scaled,
                        )
                    )
        except serial.SerialException as exc:
            self.error = str(exc)
        finally:
            self._serial_ref = None


class DepthChunkWriter:
    def __init__(self, output_dir: Path, chunk_size: int) -> None:
        self.output_dir = output_dir
        self.chunk_size = chunk_size
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._frames: list[np.ndarray] = []
        self._indices: list[int] = []
        self._chunk_index = 0
        self.files: list[str] = []

    def add(self, frame_index: int, depth: np.ndarray) -> None:
        self._frames.append(depth.copy())
        self._indices.append(frame_index)
        if len(self._frames) >= self.chunk_size:
            self.flush()

    def flush(self) -> None:
        if not self._frames:
            return
        path = self.output_dir / f"depth_chunk_{self._chunk_index:06d}.npz"
        np.savez_compressed(
            path,
            frame_index=np.asarray(self._indices, dtype=np.int64),
            depth=np.stack(self._frames, axis=0),
        )
        self.files.append(str(path))
        self._frames.clear()
        self._indices.clear()
        self._chunk_index += 1


class AsyncDepthChunkWriter:
    def __init__(
        self,
        output_dir: Path,
        chunk_size: int,
        queue_size: int = 8,
        worker_count: int = 8,
    ) -> None:
        import queue

        self.output_dir = output_dir
        self.chunk_size = chunk_size
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.queue = queue.Queue(maxsize=max(1, queue_size))
        self.stop_event = threading.Event()
        self.worker_count = max(1, worker_count)
        self.dropped = 0
        self.files: list[str] = []
        self._frames: list[np.ndarray] = []
        self._indices: list[int] = []
        self._chunk_index = 0
        self._lock = threading.Lock()
        self.threads = [
            threading.Thread(
                target=self._run,
                name=f"depth-chunk-writer-{index}",
                daemon=True,
            )
            for index in range(self.worker_count)
        ]
        for thread in self.threads:
            thread.start()

    def _next_chunk(self, frame_index: int, depth: np.ndarray) -> tuple[int, list[int], np.ndarray] | None:
        with self._lock:
            self._frames.append(depth)
            self._indices.append(frame_index)
            if len(self._frames) < self.chunk_size:
                return None
            return self._take_chunk_locked()

    def _take_chunk_locked(self) -> tuple[int, list[int], np.ndarray] | None:
        if not self._frames:
            return None
        chunk_index = self._chunk_index
        indices = self._indices
        frames = np.stack(self._frames, axis=0)
        self._frames = []
        self._indices = []
        self._chunk_index += 1
        return chunk_index, indices, frames

    def add(self, frame_index: int, depth: np.ndarray) -> None:
        try:
            self.queue.put_nowait((frame_index, depth.copy()))
        except Exception:
            self.dropped += 1

    def flush(self) -> None:
        self.stop_event.set()
        self.queue.join()
        for thread in self.threads:
            thread.join(timeout=5.0)
        with self._lock:
            chunk = self._take_chunk_locked()
        if chunk is not None:
            self._write_chunk(*chunk)

    def _write_chunk(self, chunk_index: int, indices: list[int], frames: np.ndarray) -> None:
        path = self.output_dir / f"depth_chunk_{chunk_index:06d}.npz"
        np.savez_compressed(
            path,
            frame_index=np.asarray(indices, dtype=np.int64),
            depth=frames,
        )
        with self._lock:
            self.files.append(str(path))

    def _run(self) -> None:
        import queue

        while not self.stop_event.is_set() or not self.queue.empty():
            try:
                frame_index, depth = self.queue.get(timeout=0.05)
            except queue.Empty:
                continue
            try:
                chunk = self._next_chunk(frame_index, depth)
                if chunk is not None:
                    self._write_chunk(*chunk)
            finally:
                self.queue.task_done()


class AsyncVideoWriter:
    def __init__(
        self,
        cv2,
        path: Path,
        codec: str,
        fps: int,
        width: int,
        height: int,
        queue_size: int = 120,
    ) -> None:
        import queue

        self.queue = queue.Queue(maxsize=max(1, queue_size))
        self.stop_event = threading.Event()
        self.video = cv2.VideoWriter(
            str(path),
            cv2.VideoWriter_fourcc(*codec),
            float(fps),
            (width, height),
        )
        if not self.video.isOpened():
            raise RuntimeError(f"Could not open RGB video writer at {path}.")
        self.enqueued = 0
        self.written = 0
        self.blocked_puts = 0
        self.max_queue_depth = 0
        self.thread = threading.Thread(
            target=self._run, name="rgb-video-writer", daemon=True
        )
        self.thread.start()

    def add(self, frame: np.ndarray) -> None:
        before = time.perf_counter_ns()
        self.queue.put(frame.copy())
        after = time.perf_counter_ns()
        if after - before > 1_000_000:
            self.blocked_puts += 1
        self.enqueued += 1
        self.max_queue_depth = max(self.max_queue_depth, self.queue.qsize())

    def close(self) -> None:
        self.stop_event.set()
        self.queue.join()
        self.thread.join(timeout=10.0)
        self.video.release()

    def _run(self) -> None:
        import queue

        while not self.stop_event.is_set() or not self.queue.empty():
            try:
                frame = self.queue.get(timeout=0.05)
            except queue.Empty:
                continue
            try:
                self.video.write(frame)
                self.written += 1
            finally:
                self.queue.task_done()


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Record a LeRobot-style D405 RGB-D session with optional encoder timestamps."
    )
    parser.add_argument("--list", action="store_true", help="List RealSense devices.")
    parser.add_argument("--device", help="RealSense serial number to use.")
    parser.add_argument("--width", type=int, default=640, help="Color/depth width.")
    parser.add_argument("--height", type=int, default=480, help="Color/depth height.")
    parser.add_argument("--fps", type=int, default=60, help="Requested camera FPS.")
    parser.add_argument("--frames", type=int, default=900, help="Frames to record.")
    parser.add_argument(
        "--duration-s",
        type=float,
        default=0.0,
        help="Optional duration limit in seconds. 0 means use --frames only.",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=Path("wrist_camera/recordings"),
        help="Root folder for raw session recordings.",
    )
    parser.add_argument(
        "--session-name",
        help="Session folder name. Default: session_YYYYMMDD_HHMMSS.",
    )
    parser.add_argument(
        "--task",
        default="unspecified",
        help="Short natural language task label for this recording.",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Show RGB preview. Press q to stop early.",
    )
    parser.add_argument(
        "--no-framing-guide",
        action="store_true",
        help="Hide the preview-only guide for keeping the hand and task object visible.",
    )
    parser.add_argument(
        "--live-hand-trace",
        action="store_true",
        help=(
            "Estimate and display a low-latency calibrated hand trajectory while "
            "the full-quality RGB-D session is recorded."
        ),
    )
    parser.add_argument(
        "--live-odom-width",
        type=int,
        default=320,
        help="RGB-D width used by the non-blocking live odometry worker.",
    )
    parser.add_argument(
        "--live-odom-height",
        type=int,
        default=240,
        help="RGB-D height used by the non-blocking live odometry worker.",
    )
    parser.add_argument(
        "--live-max-depth-m",
        type=float,
        default=1.0,
        help="Maximum D405 depth used for live odometry.",
    )
    parser.add_argument(
        "--live-submit-every",
        type=int,
        default=1,
        help="Submit every Nth captured frame to the newest-frame live queue.",
    )
    parser.add_argument(
        "--hand-extrinsic",
        type=Path,
        default=Path("wrist_camera/calibration/d405_to_hand_extrinsic.json"),
        help="Fixed D405-to-hand extrinsic calibration used by the live trace.",
    )
    parser.add_argument(
        "--live-iphone-orientation-json",
        type=Path,
        help=(
            "Optional live Record3D orientation JSON. When present, the live "
            "trace preview keeps D405 XYZ but draws the current orientation "
            "axes from the iPhone."
        ),
    )
    parser.add_argument(
        "--warmup-frames",
        type=int,
        default=30,
        help="Discard this many RGB-D frames before starting timestamps and recording.",
    )
    parser.add_argument(
        "--rgb-codec",
        default="mp4v",
        help="OpenCV fourcc for rgb.mp4. mp4v is the safest Windows default.",
    )
    parser.add_argument(
        "--sync-video",
        action="store_true",
        help="Write RGB video in the capture loop. Default uses a FIFO writer thread.",
    )
    parser.add_argument(
        "--video-queue-size",
        type=int,
        default=120,
        help="RGB video FIFO queue size in frames when async video writing is enabled.",
    )
    parser.add_argument(
        "--no-depth",
        action="store_true",
        help="Do not write compressed depth chunks.",
    )
    parser.add_argument(
        "--sync-depth",
        action="store_true",
        help="Write depth chunks in the capture loop. Default uses a background writer.",
    )
    parser.add_argument(
        "--depth-chunk-size",
        type=int,
        default=120,
        help="Depth frames per compressed .npz chunk.",
    )
    parser.add_argument(
        "--depth-queue-size",
        type=int,
        default=8,
        help="Background depth writer queue size in frames.",
    )
    parser.add_argument(
        "--depth-writer-threads",
        type=int,
        default=8,
        help="Number of background depth compression/writer workers.",
    )
    parser.add_argument(
        "--preview-every",
        type=int,
        default=1,
        help="Show one preview frame every N captured frames. Increase if preview lags.",
    )
    parser.add_argument(
        "--diagnostics",
        action="store_true",
        help="Print timing diagnostics and store per-frame loop timings.",
    )
    parser.add_argument(
        "--encoder-port",
        help="Optional encoder serial port, e.g. COM7.",
    )
    parser.add_argument(
        "--encoder-baud",
        type=int,
        default=230400,
        help="Encoder serial baud rate.",
    )
    parser.add_argument(
        "--encoder-timeout",
        type=float,
        default=0.05,
        help="Encoder serial read timeout in seconds.",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=Path("joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json"),
        help="Optional encoder calibration JSON for 0..1000 scaled values.",
    )
    parser.add_argument(
        "--channels",
        default="0,1,2,3,4,5",
        help="Comma-separated encoder channels to scale/store as primary state.",
    )
    parser.add_argument(
        "--table-format",
        choices=("auto", "parquet", "csv"),
        default="auto",
        help="Timestamp table format. auto tries Parquet, then CSV.",
    )
    parser.add_argument(
        "--status-every",
        type=int,
        default=30,
        help="Print status every N camera frames. 0 disables status prints.",
    )
    return parser.parse_args(argv)


def parse_channel_list(text: str) -> list[int]:
    channels: list[int] = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        channel = int(part)
        if channel < 0 or channel > 7:
            raise ValueError(f"Channel out of range 0..7: {channel}")
        channels.append(channel)
    return channels


def parse_encoder_line(line: str) -> Optional[list[int]]:
    values: list[Optional[int]] = [None] * 8
    for channel, raw in CHANNEL_RE.findall(line):
        values[int(channel)] = int(raw)
    if any(value is None for value in values):
        return None
    return [int(value) for value in values]


def load_calibration(path: Path) -> Optional[dict]:
    if not path.exists():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def scale_raw(raw: int, entry: dict) -> int:
    raw_min = float(entry["raw_min"])
    raw_max = float(entry["raw_max"])
    span = raw_max - raw_min
    scaled = 0.0 if span == 0 else (float(raw) - raw_min) / span * 1000.0
    if entry.get("invert", False):
        scaled = 1000.0 - scaled
    scaled = max(0.0, min(1000.0, scaled))
    return int(round(scaled))


def scale_encoder_values(
    raw: list[int], calibration: Optional[dict], channels: list[int]
) -> list[Optional[int]]:
    if calibration is None:
        return [None] * len(channels)
    entries = calibration.get("channels", {})
    scaled: list[Optional[int]] = []
    for channel in channels:
        entry = entries.get(str(channel))
        scaled.append(scale_raw(raw[channel], entry) if entry else None)
    return scaled


def make_session_dir(output_root: Path, session_name: Optional[str]) -> Path:
    if session_name is None:
        session_name = datetime.now().strftime("session_%Y%m%d_%H%M%S")
    session_dir = output_root / session_name
    session_dir.mkdir(parents=True, exist_ok=False)
    (session_dir / "data" / "chunk-000").mkdir(parents=True)
    (session_dir / "videos" / VIDEO_KEY / "chunk-000").mkdir(parents=True)
    (session_dir / "meta" / "episodes" / "chunk-000").mkdir(parents=True)
    (session_dir / "sidecars" / "camera" / "depth_chunks").mkdir(parents=True)
    (session_dir / "sidecars" / "encoder").mkdir(parents=True)
    return session_dir


def rows_to_table(rows: list[dict], path_without_suffix: Path, table_format: str) -> Path:
    if table_format in ("auto", "parquet"):
        try:
            import pandas as pd

            path = path_without_suffix.with_suffix(".parquet")
            pd.DataFrame(rows).to_parquet(path, index=False)
            return path
        except Exception as exc:
            if table_format == "parquet":
                raise RuntimeError(
                    "Could not write Parquet. Install pyarrow or use --table-format csv."
                ) from exc
            print(f"Parquet unavailable; writing CSV instead ({exc}).")

    path = path_without_suffix.with_suffix(".csv")
    if not rows:
        path.write_text("", encoding="utf-8")
        return path
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    return path


def encoder_samples_to_rows(samples: list[EncoderSample], channels: list[int]) -> list[dict]:
    rows: list[dict] = []
    for sample in samples:
        row = {
            "sample_index": sample.sample_index,
            "unix_time_ns": sample.unix_time_ns,
            "monotonic_time_ns": sample.monotonic_time_ns,
            "status_hex": sample.status_hex,
            "source_line": sample.source_line,
        }
        for channel in range(8):
            row[f"ch{channel}_raw"] = sample.raw[channel]
        for index, channel in enumerate(channels):
            row[f"ch{channel}_scaled"] = sample.scaled[index]
        rows.append(row)
    return rows


def nearest_encoder_sample(
    samples: list[EncoderSample], target_monotonic_ns: int, start_index: int
) -> tuple[Optional[EncoderSample], int, Optional[int]]:
    if not samples:
        return None, start_index, None

    index = min(max(start_index, 0), len(samples) - 1)
    while (
        index + 1 < len(samples)
        and abs(samples[index + 1].monotonic_time_ns - target_monotonic_ns)
        <= abs(samples[index].monotonic_time_ns - target_monotonic_ns)
    ):
        index += 1

    delta_ns = samples[index].monotonic_time_ns - target_monotonic_ns
    return samples[index], index, delta_ns


def make_lerobot_frame_rows(
    camera_rows: list[dict],
    encoder_samples: list[EncoderSample],
    channels: list[int],
    fps: int,
    task: str,
) -> list[dict]:
    rows: list[dict] = []
    encoder_index = 0
    for row_index, camera_row in enumerate(camera_rows):
        timestamp = row_index / float(fps)
        sample, encoder_index, delta_ns = nearest_encoder_sample(
            encoder_samples,
            int(camera_row["monotonic_time_ns"]),
            encoder_index,
        )

        if sample is None:
            state = [None] * len(channels)
            raw_state = [None] * len(channels)
            raw_all = [None] * 8
            encoder_sample_index = None
            encoder_delta_ns = None
        else:
            state = sample.scaled
            raw_state = [sample.raw[channel] for channel in channels]
            raw_all = sample.raw
            encoder_sample_index = sample.sample_index
            encoder_delta_ns = delta_ns

        lerobot_row = {
            "index": row_index,
            "episode_index": 0,
            "frame_index": row_index,
            "timestamp": timestamp,
            "task_index": 0,
            "task": task,
            "camera_unix_time_ns": camera_row["unix_time_ns"],
            "camera_monotonic_time_ns": camera_row["monotonic_time_ns"],
            "camera_color_timestamp_ms": camera_row["color_timestamp_ms"],
            "camera_depth_timestamp_ms": camera_row["depth_timestamp_ms"],
            "camera_color_frame_number": camera_row["color_frame_number"],
            "camera_depth_frame_number": camera_row["depth_frame_number"],
            "rgb_video_frame_index": camera_row["rgb_video_frame_index"],
            "encoder_sample_index": encoder_sample_index,
            "encoder_camera_delta_ns": encoder_delta_ns,
            STATE_KEY: state,
            RAW_STATE_KEY: raw_state,
        }
        for channel in range(8):
            lerobot_row[f"encoder.ch{channel}.raw"] = raw_all[channel]
        for index, channel in enumerate(channels):
            lerobot_row[f"encoder.ch{channel}.scaled"] = state[index]
        rows.append(lerobot_row)
    return rows


def write_tasks_table(meta_dir: Path, task: str, table_format: str) -> Path:
    rows = [{"task_index": 0, "task": task}]
    return rows_to_table(rows, meta_dir / "tasks", table_format)


def write_json(path: Path, data: dict) -> None:
    path.write_text(json.dumps(data, indent=2, default=str), encoding="utf-8")


def draw_wrist_observation_guide(cv2, rgb: np.ndarray) -> np.ndarray:
    """Draw a preview-only guide; the recorded RGB frame remains unmodified."""
    view = rgb.copy()
    height, width = view.shape[:2]
    margin_x = max(20, int(width * 0.08))
    margin_y = max(20, int(height * 0.08))
    cv2.rectangle(
        view,
        (margin_x, margin_y),
        (width - margin_x, height - margin_y),
        (0, 255, 255),
        2,
    )
    cv2.putText(
        view,
        "Keep hand, fingertips, object, and contact area visible",
        (15, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        view,
        "Preview guide is not written to the training video",
        (15, height - 15),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return view


def main(argv: Optional[list[str]] = None) -> int:
    args = parse_args(argv)
    if args.warmup_frames < 0:
        raise SystemExit("--warmup-frames must be nonnegative.")
    if args.live_submit_every < 1:
        raise SystemExit("--live-submit-every must be >= 1.")
    if args.live_hand_trace and args.no_depth:
        raise SystemExit("--live-hand-trace requires depth; remove --no-depth.")
    if args.live_hand_trace and (
        args.live_odom_width < 1
        or args.live_odom_height < 1
        or args.live_max_depth_m <= 0
    ):
        raise SystemExit("Live odometry dimensions and maximum depth must be positive.")
    channels = parse_channel_list(args.channels)
    cv2, rs = require_modules()
    serials = list_devices(rs)
    if args.list:
        return 0
    if not serials:
        return 1

    session_dir = make_session_dir(args.output_root, args.session_name)
    data_dir = session_dir / "data" / "chunk-000"
    video_dir = session_dir / "videos" / VIDEO_KEY / "chunk-000"
    meta_dir = session_dir / "meta"
    episode_meta_dir = meta_dir / "episodes" / "chunk-000"
    sidecar_camera_dir = session_dir / "sidecars" / "camera"
    sidecar_encoder_dir = session_dir / "sidecars" / "encoder"
    depth_dir = sidecar_camera_dir / "depth_chunks"
    device_serial = args.device or serials[0]
    calibration = load_calibration(args.calibration)

    encoder: Optional[EncoderRecorder] = None
    if args.encoder_port:
        encoder = EncoderRecorder(
            port=args.encoder_port,
            baud=args.encoder_baud,
            calibration=calibration,
            channels=channels,
            timeout=args.encoder_timeout,
        )
        encoder.start()

    camera = RealSenseD405Camera(
        rs=rs,
        device_serial=device_serial,
        width=args.width,
        height=args.height,
        fps=args.fps,
    )

    rgb_path = video_dir / "file-000.mp4"
    if args.sync_video:
        fourcc = cv2.VideoWriter_fourcc(*args.rgb_codec)
        video = cv2.VideoWriter(
            str(rgb_path), fourcc, float(args.fps), (args.width, args.height)
        )
        if not video.isOpened():
            raise SystemExit(
                f"Could not open RGB video writer at {rgb_path}. Try --rgb-codec mp4v."
            )
        async_video = None
    else:
        try:
            async_video = AsyncVideoWriter(
                cv2=cv2,
                path=rgb_path,
                codec=args.rgb_codec,
                fps=args.fps,
                width=args.width,
                height=args.height,
                queue_size=args.video_queue_size,
            )
        except RuntimeError as exc:
            raise SystemExit(str(exc) + " Try --rgb-codec mp4v.") from exc
        video = None

    if args.no_depth:
        depth_writer = None
    elif args.sync_depth:
        depth_writer = DepthChunkWriter(depth_dir, args.depth_chunk_size)
    else:
        depth_writer = AsyncDepthChunkWriter(
            depth_dir,
            args.depth_chunk_size,
            args.depth_queue_size,
            args.depth_writer_threads,
        )
    live_tracker = None
    live_tracker_started = False
    live_tracker_summary = None
    live_tracker_output = sidecar_camera_dir / "live_hand_odometry"
    if args.live_hand_trace:
        try:
            import open3d as o3d
        except ImportError as exc:
            raise SystemExit(
                "--live-hand-trace requires Open3D in the jinn-dexumi environment."
            ) from exc
        from live_hand_odometry import LiveHandOdometry

        live_tracker = LiveHandOdometry(
            cv2=cv2,
            o3d=o3d,
            calibration_path=args.hand_extrinsic,
            output_dir=live_tracker_output,
            odom_width=args.live_odom_width,
            odom_height=args.live_odom_height,
            max_depth_m=args.live_max_depth_m,
            iphone_orientation_path=args.live_iphone_orientation_json,
        )
    camera_rows: list[dict] = []
    timing_rows: list[dict] = []
    recording_start_unix_ns = time.time_ns()
    recording_start_monotonic_ns = time.monotonic_ns()
    stop_reason = "frame_limit"

    session_meta = {
        "session_dir": str(session_dir),
        "task": args.task,
        "start_unix_ns": recording_start_unix_ns,
        "start_monotonic_ns": recording_start_monotonic_ns,
        "device_serial": device_serial,
        "detected_serials": serials,
        "requested_camera": {"width": args.width, "height": args.height, "fps": args.fps},
        "camera_role": {
            "primary": "wrist_rgb_observation",
            "dexumi_equivalent": "OAK-1 W camera_0",
            "training_video_key": VIDEO_KEY,
            "depth": "auxiliary_d405_sidecar",
            "wrist_pose": "not_provided_by_d405",
        },
        "encoder": {
            "enabled": bool(args.encoder_port),
            "port": args.encoder_port,
            "baud": args.encoder_baud,
            "channels": channels,
            "calibration": str(args.calibration) if calibration is not None else None,
        },
        "live_hand_odometry": {
            "enabled": bool(args.live_hand_trace),
            "role": "low-latency preview; offline reconstruction remains authoritative",
            "calibration": str(args.hand_extrinsic) if args.live_hand_trace else None,
            "odom_size": [args.live_odom_width, args.live_odom_height],
            "max_depth_m": args.live_max_depth_m,
        },
        "storage": {
            "layout": "LeRobot-inspired v3 single-session layout",
            "rgb": f"videos/{VIDEO_KEY}/chunk-000/file-000.mp4",
            "data": "data/chunk-000/file-000.parquet or .csv",
            "depth_sidecar": None
            if args.no_depth
            else "sidecars/camera/depth_chunks/*.npz",
            "raw_tables": "sidecars/* for debugging-only streams",
        },
    }
    write_json(meta_dir / "recording_args.json", session_meta)

    print(f"Recording session: {session_dir}")
    print(f"Using RealSense device: {device_serial}")
    if encoder:
        print(f"Recording encoder stream from {args.encoder_port} at {args.encoder_baud}.")
    if live_tracker is not None:
        print(
            "Live calibrated hand trace enabled. It will update in a second window "
            "while full-rate RGB-D recording continues."
        )
    print("Press Ctrl+C, q in preview, or close the preview window to stop.")

    camera.start()
    if live_tracker is not None:
        live_tracker.start()
        live_tracker_started = True
    try:
        if args.warmup_frames:
            print(f"Warming up D405 for {args.warmup_frames} frames (not recorded).")
            for _ in range(args.warmup_frames):
                camera.get_frame()

        # Prime the stream and finish first-frame metadata I/O before recording.
        # Writing this metadata after frame 0 previously delayed frame 1 enough
        # to create an avoidable RealSense frame-number jump.
        priming_frame = camera.get_frame()
        intrinsics_meta = {
            "color_intrinsics_matrix": priming_frame.intrinsics.tolist(),
            "color_distortion_coefficients": (
                priming_frame.distortion.tolist()
                if priming_frame.distortion is not None
                else [0.0] * 5
            ),
            "depth_scale_m_per_unit": priming_frame.depth_scale,
            "width": args.width,
            "height": args.height,
            "fps": args.fps,
        }
        write_json(sidecar_camera_dir / "intrinsics.json", intrinsics_meta)

        recording_start_unix_ns = time.time_ns()
        recording_start_monotonic_ns = time.monotonic_ns()
        session_meta["start_unix_ns"] = recording_start_unix_ns
        session_meta["start_monotonic_ns"] = recording_start_monotonic_ns
        session_meta["camera_warmup_frames"] = args.warmup_frames
        write_json(meta_dir / "recording_args.json", session_meta)

        for frame_index in range(args.frames):
            loop_start_ns = time.perf_counter_ns()
            if args.duration_s > 0:
                elapsed_s = (time.monotonic_ns() - recording_start_monotonic_ns) / 1e9
                if elapsed_s >= args.duration_s:
                    stop_reason = "duration_limit"
                    break

            before_get_ns = time.perf_counter_ns()
            frame = camera.get_frame()
            after_get_ns = time.perf_counter_ns()
            unix_time_ns = time.time_ns()
            monotonic_time_ns = time.monotonic_ns()

            before_video_ns = time.perf_counter_ns()
            if async_video is not None:
                async_video.add(frame.rgb)
            elif video is not None:
                video.write(frame.rgb)
            after_video_ns = time.perf_counter_ns()
            if depth_writer is not None and frame.depth is not None:
                before_depth_ns = time.perf_counter_ns()
                depth_writer.add(frame_index, frame.depth)
                after_depth_ns = time.perf_counter_ns()
            else:
                before_depth_ns = after_video_ns
                after_depth_ns = after_video_ns

            if (
                live_tracker is not None
                and frame_index % args.live_submit_every == 0
                and frame.depth is not None
                and frame.depth_scale is not None
            ):
                live_tracker.submit(
                    frame_index=frame_index,
                    capture_time=frame.capture_time,
                    receive_time=frame.receive_time,
                    rgb=frame.rgb,
                    depth=frame.depth,
                    intrinsics=frame.intrinsics,
                    depth_scale_m=frame.depth_scale,
                )

            camera_rows.append(
                {
                    "frame_index": frame_index,
                    "unix_time_ns": unix_time_ns,
                    "monotonic_time_ns": monotonic_time_ns,
                    "capture_time_monotonic_s": frame.capture_time,
                    "receive_time_monotonic_s": frame.receive_time,
                    "color_frame_number": frame.color_frame_number,
                    "depth_frame_number": frame.depth_frame_number,
                    "color_timestamp_ms": frame.color_timestamp_ms,
                    "depth_timestamp_ms": frame.depth_timestamp_ms,
                    "rgb_video_frame_index": frame_index,
                    "depth_chunk_format": "npz" if depth_writer is not None else "",
                }
            )

            if args.status_every > 0 and frame_index % args.status_every == 0:
                encoder_count = len(encoder.samples) if encoder is not None else 0
                if len(camera_rows) > 1:
                    frame_gap = (
                        camera_rows[-1]["color_frame_number"]
                        - camera_rows[-2]["color_frame_number"]
                    )
                    loop_ms = (time.perf_counter_ns() - loop_start_ns) / 1e6
                else:
                    frame_gap = 0
                    loop_ms = 0.0
                print(
                    f"frame={frame_index} camera_rows={len(camera_rows)} "
                    f"encoder_samples={encoder_count} "
                    f"frame_gap={frame_gap} loop_ms={loop_ms:.1f}"
                )

            if args.preview and args.preview_every > 0 and frame_index % args.preview_every == 0:
                before_preview_ns = time.perf_counter_ns()
                preview_frame = (
                    frame.rgb
                    if args.no_framing_guide
                    else draw_wrist_observation_guide(cv2, frame.rgb)
                )
                cv2.imshow(PREVIEW_WINDOW, preview_frame)
                if live_tracker is not None:
                    cv2.imshow(LIVE_TRACE_WINDOW, live_tracker.render())
                preview_key = cv2.waitKey(1) & 0xFF
                if preview_key == ord("q"):
                    stop_reason = "preview_quit"
                    break
                try:
                    preview_visible = cv2.getWindowProperty(
                        PREVIEW_WINDOW, cv2.WND_PROP_VISIBLE
                    )
                except cv2.error:
                    preview_visible = 0.0
                if preview_visible < 1.0:
                    stop_reason = "preview_closed"
                    break
                after_preview_ns = time.perf_counter_ns()
            else:
                before_preview_ns = after_depth_ns
                after_preview_ns = after_depth_ns

            if args.diagnostics:
                timing_rows.append(
                    {
                        "frame_index": frame_index,
                        "camera_wait_ms": (after_get_ns - before_get_ns) / 1e6,
                        "video_write_ms": (after_video_ns - before_video_ns) / 1e6,
                        "depth_enqueue_ms": (after_depth_ns - before_depth_ns) / 1e6,
                        "preview_ms": (after_preview_ns - before_preview_ns) / 1e6,
                        "loop_ms": (after_preview_ns - loop_start_ns) / 1e6,
                    }
                )
    except KeyboardInterrupt:
        stop_reason = "keyboard_interrupt"
        print("\nStopped by user.")
    finally:
        camera.stop()
        if live_tracker is not None and live_tracker_started:
            try:
                live_tracker.stop()
                live_tracker_summary = live_tracker.save()
            except Exception as exc:
                live_tracker_summary = {
                    "processed_pose_count": 0,
                    "success_rate_excluding_origin": 0.0,
                    "mean_latency_ms": None,
                    "worker_error": f"{type(exc).__name__}: {exc}",
                }
                print(
                    f"Live trace warning: {live_tracker_summary['worker_error']}",
                    file=sys.stderr,
                )
        if async_video is not None:
            async_video.close()
        elif video is not None:
            video.release()
        if depth_writer is not None:
            depth_writer.flush()
        if encoder is not None:
            encoder.stop()
        cv2.destroyAllWindows()

    encoder_samples = encoder.samples if encoder is not None else []
    lerobot_rows = make_lerobot_frame_rows(
        camera_rows=camera_rows,
        encoder_samples=encoder_samples,
        channels=channels,
        fps=args.fps,
        task=args.task,
    )
    data_table = rows_to_table(lerobot_rows, data_dir / "file-000", args.table_format)
    camera_table = rows_to_table(
        camera_rows, sidecar_camera_dir / "frames", args.table_format
    )
    timing_table = None
    if args.diagnostics:
        timing_table = rows_to_table(
            timing_rows, sidecar_camera_dir / "timing", args.table_format
        )
    encoder_table = None
    encoder_error = None
    encoder_sample_count = 0
    if encoder is not None:
        encoder_rows = encoder_samples_to_rows(encoder.samples, channels)
        encoder_table = rows_to_table(
            encoder_rows, sidecar_encoder_dir / "encoder", args.table_format
        )
        encoder_error = encoder.error
        encoder_sample_count = len(encoder.samples)

    tasks_table = write_tasks_table(meta_dir, args.task, args.table_format)
    episode_rows = [
        {
            "episode_index": 0,
            "task_index": 0,
            "length": len(camera_rows),
            "from_index": 0,
            "to_index": max(0, len(camera_rows) - 1),
            "from_timestamp": 0.0,
            "to_timestamp": (len(camera_rows) - 1) / float(args.fps)
            if camera_rows
            else 0.0,
        }
    ]
    episode_table = rows_to_table(
        episode_rows, episode_meta_dir / "file-000", args.table_format
    )

    info = {
        "codebase_version": "jinn-dexumi-raw-lerobot-inspired",
        "camera_role": {
            "primary": "wrist_rgb_observation",
            "dexumi_equivalent": "OAK-1 W camera_0",
            "video_key": VIDEO_KEY,
            "depth_role": "optional_auxiliary_observation",
            "provides_wrist_6dof_pose": False,
        },
        "fps": args.fps,
        "total_episodes": 1,
        "total_frames": len(camera_rows),
        "total_tasks": 1,
        "data_path": f"data/chunk-000/{data_table.name}",
        "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
        "actual_files": {
            "data": str(data_table.relative_to(session_dir)),
            "video": str(rgb_path.relative_to(session_dir)),
            "episodes": str(episode_table.relative_to(session_dir)),
            "tasks": str(tasks_table.relative_to(session_dir)),
        },
        "features": {
            "timestamp": {"dtype": "float32", "shape": [1]},
            STATE_KEY: {
                "dtype": "float32",
                "shape": [len(channels)],
                "names": [f"ch{channel}_scaled" for channel in channels],
            },
            RAW_STATE_KEY: {
                "dtype": "float32",
                "shape": [len(channels)],
                "names": [f"ch{channel}_raw" for channel in channels],
            },
            VIDEO_KEY: {
                "dtype": "video",
                "shape": [args.height, args.width, 3],
                "names": ["height", "width", "channel"],
                "info": {
                    "video.fps": args.fps,
                    "video.codec": args.rgb_codec,
                    "video.path": f"videos/{VIDEO_KEY}/chunk-000/file-000.mp4",
                },
            },
            DEPTH_KEY: {
                "dtype": "uint16",
                "shape": [args.height, args.width],
                "sidecar": None
                if args.no_depth
                else "sidecars/camera/depth_chunks/depth_chunk_*.npz",
                "note": "Exact RealSense depth sidecar. Convert to LeRobot HEVC gray12le depth video later.",
            },
            "task": {"dtype": "string", "shape": [1]},
        },
        "notes": [
            "This is a LeRobot-inspired raw session, not yet a fully finalized LeRobotDataset.",
            "The D405 RGB video is the primary wrist observation and functional replacement for DexUMI's OAK-1 W camera_0 stream.",
            "Use data/chunk-000/file-000.* as the frame table and videos/observation.images.wrist/chunk-000/file-000.mp4 as the training-facing RGB video.",
            "Depth is stored losslessly as uint16 sidecar chunks for debugging and later conversion.",
            "The D405 does not provide the iPhone/Record3D ARKit 6-DoF wrist pose stream.",
        ],
    }
    write_json(meta_dir / "info.json", info)

    finished_meta = dict(session_meta)
    finished_meta.update(
        {
            "stop_reason": stop_reason,
            "end_unix_ns": time.time_ns(),
            "end_monotonic_ns": time.monotonic_ns(),
            "camera_frame_count": len(camera_rows),
            "encoder_sample_count": encoder_sample_count,
            "encoder_error": encoder_error,
            "live_hand_odometry_result": live_tracker_summary,
            "depth_writer_dropped": getattr(depth_writer, "dropped", 0)
            if depth_writer is not None
            else 0,
            "depth_writer": {
                "mode": "disabled"
                if depth_writer is None
                else ("sync" if args.sync_depth else "async_fifo"),
                "worker_count": getattr(depth_writer, "worker_count", 0)
                if depth_writer is not None
                else 0,
                "queue_size": args.depth_queue_size,
                "chunk_size": args.depth_chunk_size,
                "dropped": getattr(depth_writer, "dropped", 0)
                if depth_writer is not None
                else 0,
            },
            "video_writer": {
                "mode": "sync" if async_video is None else "async_fifo",
                "enqueued": getattr(async_video, "enqueued", len(camera_rows)),
                "written": getattr(async_video, "written", len(camera_rows)),
                "blocked_puts": getattr(async_video, "blocked_puts", 0),
                "max_queue_depth": getattr(async_video, "max_queue_depth", 0),
            },
            "files": {
                "rgb": str(rgb_path.relative_to(session_dir)),
                "data_table": str(data_table.relative_to(session_dir)),
                "camera_sidecar_table": str(camera_table.relative_to(session_dir)),
                "timing_sidecar_table": str(timing_table.relative_to(session_dir))
                if timing_table is not None
                else None,
                "encoder_sidecar_table": (
                    str(encoder_table.relative_to(session_dir))
                    if encoder_table is not None
                    else None
                ),
                "episode_table": str(episode_table.relative_to(session_dir)),
                "tasks_table": str(tasks_table.relative_to(session_dir)),
                "intrinsics": "sidecars/camera/intrinsics.json",
                "live_hand_odometry": (
                    "sidecars/camera/live_hand_odometry"
                    if live_tracker_summary is not None
                    else None
                ),
                "info": "meta/info.json",
            },
        }
    )
    write_json(meta_dir / "recording_args.json", finished_meta)

    print(f"Saved RGB video: {rgb_path}")
    print(f"Saved LeRobot-style data table: {data_table}")
    print(f"Saved camera sidecar table: {camera_table}")
    if live_tracker_summary is not None:
        print(f"Saved live hand trace: {live_tracker_output}")
        mean_latency = live_tracker_summary.get("mean_latency_ms")
        latency_text = "n/a" if mean_latency is None else f"{mean_latency:.1f}"
        print(
            "Live preview tracking: "
            f"poses={live_tracker_summary['processed_pose_count']} "
            f"success={live_tracker_summary['success_rate_excluding_origin'] * 100.0:.1f}% "
            f"mean_latency_ms={latency_text}"
        )
    if encoder_table is not None:
        print(f"Saved encoder table: {encoder_table}")
    if encoder_error:
        print(f"Encoder warning: {encoder_error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
