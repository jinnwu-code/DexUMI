"""Replay a recorded wrist-camera session with RGB, depth, and encoder panels.

This viewer is intentionally lightweight: it uses Tkinter from the Python
standard library, OpenCV for image/video handling, and pandas/numpy for the
saved session tables.
"""

from __future__ import annotations

import argparse
import base64
import json
import tkinter as tk
from dataclasses import dataclass
from pathlib import Path
from tkinter import ttk

import cv2
import numpy as np
import pandas as pd


REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_RECORDINGS_DIR = REPO_ROOT / "wrist_camera" / "recordings"
DEFAULT_CALIBRATION_PATH = (
    REPO_ROOT / "joint_encoder" / "calibration" / "ads1256_encoder_calibration_0_1000.json"
)


@dataclass
class DepthChunk:
    path: Path
    frame_indices: np.ndarray


class RecordingSession:
    def __init__(self, session_dir: Path, calibration: dict | None = None) -> None:
        self.session_dir = session_dir
        self.calibration = calibration
        self.info = self._read_json(session_dir / "meta" / "info.json")
        self.args = self._read_json(session_dir / "meta" / "recording_args.json")
        self.data = self._read_table(session_dir / "data" / "chunk-000" / "file-000")
        self.camera = self._read_table(session_dir / "sidecars" / "camera" / "frames")
        self.timing = self._read_table(session_dir / "sidecars" / "camera" / "timing")
        self.encoder = self._read_table(session_dir / "sidecars" / "encoder" / "encoder")

        self.video_path = (
            session_dir
            / "videos"
            / "observation.images.wrist"
            / "chunk-000"
            / "file-000.mp4"
        )
        self.video = cv2.VideoCapture(str(self.video_path))
        if not self.video.isOpened():
            raise RuntimeError(f"Could not open RGB video: {self.video_path}")

        self.depth_chunks = self._index_depth_chunks(
            session_dir / "sidecars" / "camera" / "depth_chunks"
        )
        self.depth_frame_to_chunk: dict[int, tuple[int, int]] = {}
        for chunk_i, chunk in enumerate(self.depth_chunks):
            for local_i, frame_i in enumerate(chunk.frame_indices):
                self.depth_frame_to_chunk[int(frame_i)] = (chunk_i, local_i)
        self._cached_chunk_i: int | None = None
        self._cached_depth: np.ndarray | None = None

        self.frame_count = min(
            len(self.data),
            len(self.camera),
            int(self.video.get(cv2.CAP_PROP_FRAME_COUNT)),
        )
        self.fps = float(self.info.get("fps") or self.video.get(cv2.CAP_PROP_FPS) or 30.0)

    def close(self) -> None:
        self.video.release()

    @staticmethod
    def _read_json(path: Path) -> dict:
        if not path.exists():
            return {}
        return json.loads(path.read_text(encoding="utf-8"))

    @staticmethod
    def _read_table(stem: Path) -> pd.DataFrame:
        parquet_path = stem.with_suffix(".parquet")
        csv_path = stem.with_suffix(".csv")
        if parquet_path.exists():
            return pd.read_parquet(parquet_path)
        if csv_path.exists():
            return pd.read_csv(csv_path)
        raise FileNotFoundError(f"Missing table: {parquet_path} or {csv_path}")

    @staticmethod
    def _index_depth_chunks(depth_dir: Path) -> list[DepthChunk]:
        chunks: list[DepthChunk] = []
        for path in sorted(depth_dir.glob("depth_chunk_*.npz")):
            with np.load(path) as z:
                if "frame_index" not in z.files:
                    continue
                chunks.append(DepthChunk(path=path, frame_indices=z["frame_index"].copy()))
        return chunks

    def read_rgb(self, frame_index: int) -> np.ndarray:
        self.video.set(cv2.CAP_PROP_POS_FRAMES, int(frame_index))
        ok, frame = self.video.read()
        if not ok:
            raise RuntimeError(f"Could not read video frame {frame_index}")
        return frame

    def read_depth(self, frame_index: int) -> np.ndarray | None:
        match = self.depth_frame_to_chunk.get(int(frame_index))
        if match is None:
            return None
        chunk_i, local_i = match
        if self._cached_chunk_i != chunk_i:
            with np.load(self.depth_chunks[chunk_i].path) as z:
                self._cached_depth = z["depth"].copy()
            self._cached_chunk_i = chunk_i
        if self._cached_depth is None:
            return None
        return self._cached_depth[int(local_i)]

    def encoder_values(self, frame_index: int) -> list[float]:
        row = self.data.iloc[int(frame_index)]
        values: list[float] = []
        for i in range(6):
            raw_key = f"encoder.ch{i}.raw"
            scaled_key = f"encoder.ch{i}.scaled"
            if self.calibration is not None and raw_key in row:
                entry = self.calibration.get("channels", {}).get(str(i))
                if entry is not None:
                    values.append(scale_raw(float(row[raw_key]), entry))
                    continue
            values.append(float(row[scaled_key]) if scaled_key in row else 0.0)
        return values

    def metadata_lines(self, frame_index: int) -> list[str]:
        row = self.data.iloc[int(frame_index)]
        camera_row = self.camera.iloc[int(frame_index)]
        delta_ms = float(row.get("encoder_camera_delta_ns", 0.0)) / 1e6
        return [
            f"session: {self.session_dir.name}",
            f"task: {self.args.get('task', row.get('task', ''))}",
            f"frame: {frame_index + 1}/{self.frame_count}",
            f"timestamp: {float(row.get('timestamp', 0.0)):.3f} s",
            f"rgb frame #: {int(camera_row.get('color_frame_number', -1))}",
            f"depth frame #: {int(camera_row.get('depth_frame_number', -1))}",
            f"encoder-camera dt: {delta_ms:.2f} ms",
        ]


def find_sessions(recordings_dir: Path) -> list[Path]:
    if not recordings_dir.exists():
        return []
    sessions = [
        d
        for d in recordings_dir.iterdir()
        if d.is_dir()
        and d.name.startswith("session_")
        and (d / "data" / "chunk-000" / "file-000.parquet").exists()
    ]
    return sorted(sessions, key=lambda p: p.stat().st_mtime, reverse=True)


def load_calibration(path: Path | None) -> dict | None:
    if path is None or not path.exists():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def scale_raw(raw: float, entry: dict) -> float:
    raw_min = float(entry["raw_min"])
    raw_max = float(entry["raw_max"])
    span = raw_max - raw_min
    scaled = 0.0 if span == 0 else (raw - raw_min) / span * 1000.0
    if bool(entry.get("invert", False)):
        scaled = 1000.0 - scaled
    return max(0.0, min(1000.0, scaled))


def depth_to_bgr(depth: np.ndarray | None, size: tuple[int, int]) -> np.ndarray:
    width, height = size
    if depth is None:
        image = np.zeros((height, width, 3), dtype=np.uint8)
        cv2.putText(image, "No depth frame", (40, height // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (240, 240, 240), 2)
        return image

    depth_small = cv2.resize(depth, (width, height), interpolation=cv2.INTER_NEAREST)
    valid = depth_small[depth_small > 0]
    if valid.size == 0:
        norm = np.zeros_like(depth_small, dtype=np.uint8)
    else:
        lo = float(np.percentile(valid, 2))
        hi = float(np.percentile(valid, 98))
        if hi <= lo:
            hi = lo + 1.0
        norm = np.clip((depth_small.astype(np.float32) - lo) * 255.0 / (hi - lo), 0, 255)
        norm = norm.astype(np.uint8)
    return cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)


def draw_encoder_panel(
    canvas: np.ndarray,
    values: list[float],
    top_left: tuple[int, int],
    size: tuple[int, int],
) -> None:
    x0, y0 = top_left
    width, height = size
    cv2.rectangle(canvas, (x0, y0), (x0 + width, y0 + height), (28, 31, 36), -1)
    cv2.putText(canvas, "Scaled encoder state (0-1000)", (x0 + 20, y0 + 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (235, 235, 235), 2)

    bar_left = x0 + 88
    bar_right = x0 + width - 28
    bar_width = bar_right - bar_left
    row_h = 42
    start_y = y0 + 62
    colors = [
        (94, 173, 255),
        (111, 221, 160),
        (255, 199, 92),
        (255, 132, 108),
        (191, 141, 255),
        (88, 218, 232),
    ]
    for i, raw_value in enumerate(values):
        value = max(0.0, min(1000.0, float(raw_value)))
        y = start_y + i * row_h
        cv2.putText(canvas, f"CH{i}", (x0 + 24, y + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (230, 230, 230), 2)
        cv2.rectangle(canvas, (bar_left, y), (bar_right, y + 24), (64, 68, 75), -1)
        fill = int(bar_left + bar_width * value / 1000.0)
        cv2.rectangle(canvas, (bar_left, y), (fill, y + 24), colors[i], -1)
        cv2.rectangle(canvas, (bar_left, y), (bar_right, y + 24), (145, 145, 145), 1)
        cv2.putText(canvas, f"{value:6.1f}", (bar_right - 96, y + 19), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (250, 250, 250), 1)


def draw_text_panel(
    canvas: np.ndarray,
    lines: list[str],
    top_left: tuple[int, int],
    size: tuple[int, int],
) -> None:
    x0, y0 = top_left
    width, height = size
    cv2.rectangle(canvas, (x0, y0), (x0 + width, y0 + height), (22, 24, 28), -1)
    for i, line in enumerate(lines):
        y = y0 + 32 + i * 31
        cv2.putText(canvas, line[:72], (x0 + 18, y), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 235, 235), 1)


def compose_frame(session: RecordingSession, frame_index: int) -> np.ndarray:
    rgb = session.read_rgb(frame_index)
    depth = session.read_depth(frame_index)

    top_w, top_h = 640, 480
    rgb_panel = cv2.resize(rgb, (top_w, top_h), interpolation=cv2.INTER_AREA)
    depth_panel = depth_to_bgr(depth, (top_w, top_h))

    canvas = np.zeros((760, 1280, 3), dtype=np.uint8)
    canvas[:] = (12, 14, 18)
    canvas[0:top_h, 0:top_w] = rgb_panel
    canvas[0:top_h, top_w:top_w * 2] = depth_panel

    cv2.rectangle(canvas, (0, 0), (top_w - 1, top_h - 1), (210, 210, 210), 1)
    cv2.rectangle(canvas, (top_w, 0), (top_w * 2 - 1, top_h - 1), (210, 210, 210), 1)
    cv2.putText(canvas, "RGB", (18, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2)
    cv2.putText(canvas, "Depth", (top_w + 18, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2)

    draw_encoder_panel(canvas, session.encoder_values(frame_index), (0, 480), (760, 280))
    draw_text_panel(canvas, session.metadata_lines(frame_index), (760, 480), (520, 280))
    return canvas


class ReplayApp:
    def __init__(
        self,
        root: tk.Tk,
        recordings_dir: Path,
        initial_session: Path | None,
        calibration_path: Path | None,
    ) -> None:
        self.root = root
        self.root.title("Jinn DexUMI Recording Replay")
        self.recordings_dir = recordings_dir
        self.sessions = find_sessions(recordings_dir)
        self.calibration_path = calibration_path
        self.calibration = load_calibration(calibration_path)
        self.session: RecordingSession | None = None
        self.frame_index = 0
        self.playing = False
        self.photo: tk.PhotoImage | None = None

        self.session_var = tk.StringVar()
        self.status_var = tk.StringVar(value="Select a recording session.")
        self.speed_var = tk.DoubleVar(value=1.0)

        self._build_ui()

        if initial_session is not None:
            initial_session = initial_session.resolve()
            for session_dir in self.sessions:
                if session_dir.resolve() == initial_session:
                    self.session_var.set(session_dir.name)
                    break
        elif self.sessions:
            self.session_var.set(self.sessions[0].name)
        self.load_selected_session()

    def _build_ui(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(side=tk.TOP, fill=tk.X)

        ttk.Label(top, text="Session").pack(side=tk.LEFT)
        self.session_box = ttk.Combobox(
            top,
            textvariable=self.session_var,
            values=[p.name for p in self.sessions],
            width=34,
            state="readonly",
        )
        self.session_box.pack(side=tk.LEFT, padx=6)
        ttk.Button(top, text="Load", command=self.load_selected_session).pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Refresh", command=self.refresh_sessions).pack(side=tk.LEFT, padx=4)

        ttk.Label(top, text="Speed").pack(side=tk.LEFT, padx=(18, 4))
        self.speed_box = ttk.Combobox(top, values=["0.25", "0.5", "1.0", "2.0", "4.0"], width=6, state="readonly")
        self.speed_box.set("1.0")
        self.speed_box.pack(side=tk.LEFT)
        self.speed_box.bind("<<ComboboxSelected>>", self._speed_changed)

        self.image_label = ttk.Label(self.root)
        self.image_label.pack(side=tk.TOP, padx=8, pady=4)

        controls = ttk.Frame(self.root, padding=8)
        controls.pack(side=tk.TOP, fill=tk.X)
        ttk.Button(controls, text="|<", command=lambda: self.seek(0)).pack(side=tk.LEFT, padx=3)
        ttk.Button(controls, text="<", command=lambda: self.seek(self.frame_index - 1)).pack(side=tk.LEFT, padx=3)
        self.play_button = ttk.Button(controls, text="Play", command=self.toggle_play)
        self.play_button.pack(side=tk.LEFT, padx=3)
        ttk.Button(controls, text=">", command=lambda: self.seek(self.frame_index + 1)).pack(side=tk.LEFT, padx=3)
        ttk.Button(controls, text=">|", command=self.seek_last).pack(side=tk.LEFT, padx=3)

        self.slider = ttk.Scale(controls, from_=0, to=0, orient=tk.HORIZONTAL, command=self._slider_changed)
        self.slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=8)

        ttk.Label(self.root, textvariable=self.status_var, padding=(8, 0, 8, 8)).pack(side=tk.TOP, fill=tk.X)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def refresh_sessions(self) -> None:
        self.sessions = find_sessions(self.recordings_dir)
        self.session_box.configure(values=[p.name for p in self.sessions])
        if self.sessions and self.session_var.get() not in [p.name for p in self.sessions]:
            self.session_var.set(self.sessions[0].name)

    def _speed_changed(self, _event: object | None = None) -> None:
        try:
            self.speed_var.set(float(self.speed_box.get()))
        except ValueError:
            self.speed_var.set(1.0)

    def load_selected_session(self) -> None:
        name = self.session_var.get()
        if not name:
            self.status_var.set("No session selected.")
            return
        match = next((p for p in self.sessions if p.name == name), None)
        if match is None:
            self.status_var.set(f"Session not found: {name}")
            return
        if self.session is not None:
            self.session.close()
        self.playing = False
        self.play_button.configure(text="Play")
        try:
            self.session = RecordingSession(match, calibration=self.calibration)
        except Exception as exc:
            self.session = None
            self.status_var.set(f"Failed to load {name}: {exc}")
            return
        self.frame_index = 0
        self.slider.configure(to=max(0, self.session.frame_count - 1))
        cal_text = (
            f" recalibrated with {self.calibration_path.name}"
            if self.calibration is not None and self.calibration_path is not None
            else " using stored scaled values"
        )
        self.status_var.set(f"Loaded {name}: {self.session.frame_count} frames at {self.session.fps:.1f} fps,{cal_text}.")
        self.render()

    def _slider_changed(self, value: str) -> None:
        if self.session is None:
            return
        new_index = int(round(float(value)))
        if new_index != self.frame_index:
            self.frame_index = max(0, min(self.session.frame_count - 1, new_index))
            self.render(update_slider=False)

    def seek(self, frame_index: int) -> None:
        if self.session is None:
            return
        self.frame_index = max(0, min(self.session.frame_count - 1, int(frame_index)))
        self.render()

    def seek_last(self) -> None:
        if self.session is not None:
            self.seek(self.session.frame_count - 1)

    def toggle_play(self) -> None:
        if self.session is None:
            return
        self.playing = not self.playing
        self.play_button.configure(text="Pause" if self.playing else "Play")
        if self.playing:
            self._play_tick()

    def _play_tick(self) -> None:
        if not self.playing or self.session is None:
            return
        if self.frame_index >= self.session.frame_count - 1:
            self.playing = False
            self.play_button.configure(text="Play")
            return
        self.frame_index += 1
        self.render()
        delay_ms = int(1000.0 / max(1.0, self.session.fps * self.speed_var.get()))
        self.root.after(max(1, delay_ms), self._play_tick)

    def render(self, update_slider: bool = True) -> None:
        if self.session is None:
            return
        try:
            frame = compose_frame(self.session, self.frame_index)
        except Exception as exc:
            self.status_var.set(f"Render failed at frame {self.frame_index}: {exc}")
            return
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        ok, png = cv2.imencode(".png", rgb)
        if not ok:
            self.status_var.set("Could not encode replay panel.")
            return
        encoded = base64.b64encode(png.tobytes()).decode("ascii")
        self.photo = tk.PhotoImage(data=encoded)
        self.image_label.configure(image=self.photo)
        if update_slider:
            self.slider.set(self.frame_index)
        self.status_var.set(
            f"{self.session.session_dir.name} | frame {self.frame_index + 1}/{self.session.frame_count}"
        )

    def close(self) -> None:
        self.playing = False
        if self.session is not None:
            self.session.close()
        self.root.destroy()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--recordings-dir",
        type=Path,
        default=DEFAULT_RECORDINGS_DIR,
        help="Directory containing session_* recording folders.",
    )
    parser.add_argument(
        "--session",
        type=Path,
        default=None,
        help="Optional session folder to load first.",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=DEFAULT_CALIBRATION_PATH,
        help="Calibration JSON used to recompute encoder scale bars from raw values. Use an empty/missing path to fall back to stored scaled values.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    root = tk.Tk()
    app = ReplayApp(root, args.recordings_dir, args.session, args.calibration)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
