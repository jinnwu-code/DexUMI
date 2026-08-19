#!/usr/bin/env python3
"""Create an interactive 3D animation for offline pose tracking output."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from project_runtime import conda_install_hint


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--input",
        type=Path,
        help="Offline pose output folder containing trajectory.csv.",
    )
    parser.add_argument(
        "--trajectory",
        type=Path,
        help="Path to trajectory.csv. Overrides --input.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="Output HTML path. Default: <trajectory folder>/trajectory_3d_animation.html.",
    )
    parser.add_argument(
        "--stride",
        type=int,
        default=1,
        help="Use every Nth pose in the animation. Increase for long trajectories.",
    )
    parser.add_argument(
        "--axis-scale",
        type=float,
        default=0.0005,
        help="Camera orientation axis length in meters.",
    )
    parser.add_argument(
        "--frame-ms",
        type=int,
        default=80,
        help="Legacy animation frame duration in milliseconds. Used only when --playback-hz is 0.",
    )
    parser.add_argument(
        "--playback-hz",
        type=float,
        default=60.0,
        help="Target browser playback refresh rate. 60 gives a 60 Hz timestamp-driven replay.",
    )
    parser.add_argument(
        "--title",
        default="Offline Wrist Camera 3D Pose Animation",
        help="Plot title.",
    )
    parser.add_argument(
        "--axis-label-prefix",
        default="camera",
        help="Prefix for orientation and plot axes, such as camera or hand.",
    )
    return parser.parse_args()


def resolve_paths(args: argparse.Namespace) -> tuple[Path, Path]:
    if args.trajectory:
        trajectory_path = args.trajectory
    elif args.input:
        trajectory_path = args.input / "trajectory.csv"
    else:
        raise SystemExit("Provide either --input <output_folder> or --trajectory <trajectory.csv>.")

    trajectory_path = trajectory_path.resolve()
    if not trajectory_path.exists():
        raise SystemExit(f"Trajectory file not found: {trajectory_path}")

    output_path = args.output.resolve() if args.output else trajectory_path.parent / "trajectory_3d_animation.html"
    output_path.parent.mkdir(parents=True, exist_ok=True)
    return trajectory_path, output_path


def pose_matrix(row: pd.Series) -> np.ndarray:
    keys = [f"pose_{i}" for i in range(16)]
    if all(key in row for key in keys):
        return np.array([float(row[key]) for key in keys], dtype=float).reshape(4, 4)

    pose = np.eye(4, dtype=float)
    pose[:3, 3] = [float(row["tx_m"]), float(row["ty_m"]), float(row["tz_m"])]
    return pose


def fixed_bounds(values: np.ndarray, pad_fraction: float = 0.15) -> tuple[float, float]:
    lo = float(np.nanmin(values))
    hi = float(np.nanmax(values))
    span = hi - lo
    if not np.isfinite(span) or span <= 0:
        center = (lo + hi) / 2.0
        return center - 0.001, center + 0.001
    pad = span * pad_fraction
    return lo - pad, hi + pad


def load_trajectory(path: Path, stride: int) -> pd.DataFrame:
    df = pd.read_csv(path)
    required = {"timestamp_s", "tx_m", "ty_m", "tz_m"}
    missing = required.difference(df.columns)
    if missing:
        raise SystemExit(f"Trajectory CSV is missing required columns: {sorted(missing)}")

    if stride < 1:
        raise SystemExit("--stride must be >= 1")
    df = df.iloc[::stride].copy().reset_index(drop=True)
    if len(df) == 0:
        raise SystemExit("No trajectory rows remain after applying --stride.")
    return df


def make_axis_trace(
    origin: np.ndarray, rotation: np.ndarray, scale: float, axis_label_prefix: str
):
    import plotly.graph_objects as go

    colors = ["red", "green", "blue"]
    names = [f"{axis_label_prefix} x", f"{axis_label_prefix} y", f"{axis_label_prefix} z"]
    traces = []
    for idx, (color, name) in enumerate(zip(colors, names)):
        endpoint = origin + rotation[:, idx] * scale
        traces.append(
            go.Scatter3d(
                x=[origin[0], endpoint[0]],
                y=[origin[1], endpoint[1]],
                z=[origin[2], endpoint[2]],
                mode="lines",
                line=dict(color=color, width=6),
                name=name,
                showlegend=False,
            )
        )
    return traces


def rotation_to_quaternion_wxyz(rotation: np.ndarray) -> list[float]:
    trace = float(np.trace(rotation))
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (rotation[2, 1] - rotation[1, 2]) / s
        qy = (rotation[0, 2] - rotation[2, 0]) / s
        qz = (rotation[1, 0] - rotation[0, 1]) / s
    else:
        diag = np.diag(rotation)
        idx = int(np.argmax(diag))
        if idx == 0:
            s = np.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            qw = (rotation[2, 1] - rotation[1, 2]) / s
            qx = 0.25 * s
            qy = (rotation[0, 1] + rotation[1, 0]) / s
            qz = (rotation[0, 2] + rotation[2, 0]) / s
        elif idx == 1:
            s = np.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            qw = (rotation[0, 2] - rotation[2, 0]) / s
            qx = (rotation[0, 1] + rotation[1, 0]) / s
            qy = 0.25 * s
            qz = (rotation[1, 2] + rotation[2, 1]) / s
        else:
            s = np.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            qw = (rotation[1, 0] - rotation[0, 1]) / s
            qx = (rotation[0, 2] + rotation[2, 0]) / s
            qy = (rotation[1, 2] + rotation[2, 1]) / s
            qz = 0.25 * s

    quat = np.array([qw, qx, qy, qz], dtype=float)
    norm = float(np.linalg.norm(quat))
    if norm <= 0 or not np.isfinite(norm):
        return [1.0, 0.0, 0.0, 0.0]
    quat /= norm
    if quat[0] < 0:
        quat *= -1.0
    return [float(v) for v in quat]


def median_source_hz(time_values: np.ndarray) -> float | None:
    if len(time_values) < 2:
        return None
    diffs = np.diff(time_values)
    diffs = diffs[np.isfinite(diffs) & (diffs > 0)]
    if len(diffs) == 0:
        return None
    return float(1.0 / np.median(diffs))


def create_animation(
    df: pd.DataFrame,
    output_path: Path,
    title: str,
    axis_scale: float,
    frame_ms: int,
    playback_hz: float,
    axis_label_prefix: str,
) -> dict:
    try:
        import plotly.graph_objects as go
        import plotly.io as pio
    except ImportError as exc:
        raise SystemExit(conda_install_hint("plotly")) from exc

    xyz = df[["tx_m", "ty_m", "tz_m"]].to_numpy(dtype=float)
    poses = [pose_matrix(row) for _, row in df.iterrows()]
    time_values = df["timestamp_s"].to_numpy(dtype=float)
    time_values = time_values - float(time_values[0])
    frame_values = df["frame_index"].to_numpy() if "frame_index" in df else np.arange(len(df))
    success_values = df["success"].astype(str).to_numpy() if "success" in df else np.array(["True"] * len(df))
    quaternions = np.array(
        [rotation_to_quaternion_wxyz(pose[:3, :3]) for pose in poses],
        dtype=float,
    )

    has_rotvec = {"rotvec_x_deg", "rotvec_y_deg", "rotvec_z_deg"}.issubset(df.columns)
    has_euler = {"roll_x_deg", "pitch_y_deg", "yaw_z_deg"}.issubset(df.columns)
    hover = []
    for row_index, ((x, y, z), frame, time, success) in enumerate(
        zip(xyz, frame_values, time_values, success_values)
    ):
        parts = [
            f"frame={frame}",
            f"t={time:.3f}s",
            f"success={success}",
            f"x={x:.5g} m",
            f"y={y:.5g} m",
            f"z={z:.5g} m",
        ]
        if has_rotvec:
            parts.append(
                "rotvec_deg="
                f"({float(df.loc[row_index, 'rotvec_x_deg']):+.2f}, "
                f"{float(df.loc[row_index, 'rotvec_y_deg']):+.2f}, "
                f"{float(df.loc[row_index, 'rotvec_z_deg']):+.2f})"
            )
        if has_euler:
            parts.append(
                "rpy_deg="
                f"({float(df.loc[row_index, 'roll_x_deg']):+.2f}, "
                f"{float(df.loc[row_index, 'pitch_y_deg']):+.2f}, "
                f"{float(df.loc[row_index, 'yaw_z_deg']):+.2f})"
            )
        hover.append("<br>".join(parts))

    xlim = fixed_bounds(xyz[:, 0])
    ylim = fixed_bounds(xyz[:, 1])
    zlim = fixed_bounds(xyz[:, 2])

    initial_pose = poses[0]
    initial_origin = initial_pose[:3, 3]
    initial_axes = make_axis_trace(
        initial_origin, initial_pose[:3, :3], axis_scale, axis_label_prefix
    )

    fig = go.Figure(
        data=[
            go.Scatter3d(
                x=xyz[:, 0],
                y=xyz[:, 1],
                z=xyz[:, 2],
                mode="lines",
                line=dict(color="#4c78a8", width=5),
                name="full trajectory",
                text=hover,
                hoverinfo="text",
            ),
            go.Scatter3d(
                x=[xyz[0, 0]],
                y=[xyz[0, 1]],
                z=[xyz[0, 2]],
                mode="lines",
                line=dict(color="#54a24b", width=7),
                name="played path",
                text=[hover[0]],
                hoverinfo="text",
            ),
            go.Scatter3d(
                x=[xyz[0, 0]],
                y=[xyz[0, 1]],
                z=[xyz[0, 2]],
                mode="markers",
                marker=dict(color="#f58518", size=7),
                name="current pose",
                text=[hover[0]],
                hoverinfo="text",
            ),
            *initial_axes,
        ]
    )

    fig.update_layout(
        title=title,
        scene=dict(
            xaxis=dict(title=f"{axis_label_prefix} x (m)", range=xlim, autorange=False),
            yaxis=dict(title=f"{axis_label_prefix} y (m)", range=ylim, autorange=False),
            zaxis=dict(title=f"{axis_label_prefix} z (m)", range=zlim, autorange=False),
            aspectmode="cube",
        ),
        margin=dict(l=0, r=0, t=55, b=0),
        legend=dict(x=0.02, y=0.98),
    )

    duration_s = float(time_values[-1]) if len(time_values) else 0.0
    playback_hz = float(playback_hz)
    if playback_hz <= 0:
        playback_hz = 1000.0 / float(frame_ms) if frame_ms > 0 else 60.0
    payload = {
        "times": [float(v) for v in time_values],
        "xyz": xyz.tolist(),
        "quat_wxyz": quaternions.tolist(),
        "frames": [int(v) if np.issubdtype(np.asarray(frame_values).dtype, np.integer) else str(v) for v in frame_values],
        "hover": hover,
        "axisScale": float(axis_scale),
        "playbackHz": float(playback_hz),
        "durationS": duration_s,
    }
    controls_html = """
<div id="trajectory-controls" style="font-family:Arial,sans-serif;margin:8px 0 4px 0;display:flex;gap:8px;align-items:center;flex-wrap:wrap;">
  <button id="trajectory-play" type="button">Play</button>
  <button id="trajectory-pause" type="button">Pause</button>
  <button id="trajectory-reset" type="button">Reset</button>
  <input id="trajectory-slider" type="range" min="0" max="1000" value="0" step="1" style="width:min(560px,70vw);">
  <span id="trajectory-time">0.000 s</span>
</div>
"""
    post_script = f"""
(function() {{
  const gd = document.getElementById('{{plot_id}}');
  const payload = {json.dumps(payload)};
  const controls = gd.insertAdjacentHTML ? gd : gd.parentElement;
  gd.insertAdjacentHTML('beforebegin', {json.dumps(controls_html)});
  const playButton = document.getElementById('trajectory-play');
  const pauseButton = document.getElementById('trajectory-pause');
  const resetButton = document.getElementById('trajectory-reset');
  const slider = document.getElementById('trajectory-slider');
  const timeLabel = document.getElementById('trajectory-time');
  const times = payload.times;
  const xyz = payload.xyz;
  const quats = payload.quat_wxyz;
  const axisScale = payload.axisScale;
  const duration = Math.max(payload.durationS, 0.000001);
  const frameIntervalMs = 1000.0 / Math.max(payload.playbackHz, 1.0);
  let playing = false;
  let currentT = 0.0;
  let playStartWall = 0.0;
  let playStartT = 0.0;
  let lastDrawWall = -Infinity;

  function lerp(a, b, u) {{ return a + (b - a) * u; }}
  function normalize(q) {{
    const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1.0;
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
  }}
  function slerp(a, b, u) {{
    let cos = a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3];
    let bb = b;
    if (cos < 0) {{
      cos = -cos;
      bb = [-b[0], -b[1], -b[2], -b[3]];
    }}
    if (cos > 0.9995) {{
      return normalize([
        lerp(a[0], bb[0], u),
        lerp(a[1], bb[1], u),
        lerp(a[2], bb[2], u),
        lerp(a[3], bb[3], u)
      ]);
    }}
    const theta0 = Math.acos(Math.min(Math.max(cos, -1), 1));
    const sin0 = Math.sin(theta0);
    const theta = theta0 * u;
    const s0 = Math.cos(theta) - cos * Math.sin(theta) / sin0;
    const s1 = Math.sin(theta) / sin0;
    return [
      s0*a[0] + s1*bb[0],
      s0*a[1] + s1*bb[1],
      s0*a[2] + s1*bb[2],
      s0*a[3] + s1*bb[3]
    ];
  }}
  function quatToRot(q) {{
    const w=q[0], x=q[1], y=q[2], z=q[3];
    return [
      [1-2*y*y-2*z*z, 2*x*y-2*z*w, 2*x*z+2*y*w],
      [2*x*y+2*z*w, 1-2*x*x-2*z*z, 2*y*z-2*x*w],
      [2*x*z-2*y*w, 2*y*z+2*x*w, 1-2*x*x-2*y*y]
    ];
  }}
  function indexForTime(t) {{
    let lo = 0, hi = times.length - 1;
    while (lo < hi - 1) {{
      const mid = Math.floor((lo + hi) / 2);
      if (times[mid] <= t) lo = mid; else hi = mid;
    }}
    return lo;
  }}
  function sampleAt(t) {{
    if (times.length === 1 || t <= times[0]) return {{i: 0, p: xyz[0], q: quats[0]}};
    if (t >= times[times.length - 1]) {{
      const i = times.length - 1;
      return {{i: i, p: xyz[i], q: quats[i]}};
    }}
    const i = indexForTime(t);
    const dt = Math.max(times[i + 1] - times[i], 1e-9);
    const u = (t - times[i]) / dt;
    return {{
      i: i,
      p: [
        lerp(xyz[i][0], xyz[i + 1][0], u),
        lerp(xyz[i][1], xyz[i + 1][1], u),
        lerp(xyz[i][2], xyz[i + 1][2], u)
      ],
      q: slerp(quats[i], quats[i + 1], u)
    }};
  }}
  function axisLine(p, rot, col) {{
    return {{
      x: [[p[0], p[0] + rot[0][col] * axisScale]],
      y: [[p[1], p[1] + rot[1][col] * axisScale]],
      z: [[p[2], p[2] + rot[2][col] * axisScale]]
    }};
  }}
  function draw(t) {{
    currentT = Math.min(Math.max(t, 0), duration);
    const s = sampleAt(currentT);
    const playedEnd = Math.min(s.i + 1, xyz.length);
    const played = xyz.slice(0, playedEnd);
    const rot = quatToRot(s.q);
    const ax = axisLine(s.p, rot, 0);
    const ay = axisLine(s.p, rot, 1);
    const az = axisLine(s.p, rot, 2);
    Plotly.restyle(gd, {{
      x: [played.map(v => v[0]), [s.p[0]], ax.x[0], ay.x[0], az.x[0]],
      y: [played.map(v => v[1]), [s.p[1]], ax.y[0], ay.y[0], az.y[0]],
      z: [played.map(v => v[2]), [s.p[2]], ax.z[0], ay.z[0], az.z[0]],
      text: [payload.hover.slice(0, playedEnd), [payload.hover[s.i]], null, null, null]
    }}, [1, 2, 3, 4, 5]);
    slider.value = String(Math.round((currentT / duration) * 1000));
    timeLabel.textContent = currentT.toFixed(3) + ' s / ' + duration.toFixed(3) + ' s';
  }}
  function tick(wall) {{
    if (!playing) return;
    currentT = playStartT + (wall - playStartWall) / 1000.0;
    if (currentT >= duration) {{
      currentT = duration;
      playing = false;
      draw(currentT);
      return;
    }}
    if (wall - lastDrawWall >= frameIntervalMs * 0.8) {{
      draw(currentT);
      lastDrawWall = wall;
    }}
    requestAnimationFrame(tick);
  }}
  function play() {{
    if (playing) return;
    if (currentT >= duration) currentT = 0;
    playing = true;
    playStartT = currentT;
    playStartWall = performance.now();
    lastDrawWall = -Infinity;
    requestAnimationFrame(tick);
  }}
  function pause() {{
    playing = false;
  }}
  playButton.addEventListener('click', play);
  pauseButton.addEventListener('click', pause);
  resetButton.addEventListener('click', function() {{ pause(); draw(0); }});
  slider.addEventListener('input', function() {{ pause(); draw((Number(slider.value) / 1000.0) * duration); }});
  draw(0);
}})();
"""
    html = pio.to_html(
        fig,
        include_plotlyjs=True,
        full_html=True,
        post_script=post_script,
        config={"responsive": True},
    )
    output_path.write_text(html, encoding="utf-8")
    source_hz = median_source_hz(time_values)
    summary = {
        "source_samples": int(len(df)),
        "source_hz_median": source_hz,
        "playback_hz": float(playback_hz),
        "duration_s": duration_s,
        "timestamp_interpolation": True,
        "output": str(output_path),
        "x_range_m": [float(np.nanmin(xyz[:, 0])), float(np.nanmax(xyz[:, 0]))],
        "y_range_m": [float(np.nanmin(xyz[:, 1])), float(np.nanmax(xyz[:, 1]))],
        "z_range_m": [float(np.nanmin(xyz[:, 2])), float(np.nanmax(xyz[:, 2]))],
        "final_xyz_m": [float(v) for v in xyz[-1]],
        "axis_label_prefix": axis_label_prefix,
        "has_rotation_vector_deg": bool(has_rotvec),
        "has_euler_xyz_deg": bool(has_euler),
    }
    output_path.with_suffix(".summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> int:
    args = parse_args()
    trajectory_path, output_path = resolve_paths(args)
    df = load_trajectory(trajectory_path, args.stride)
    summary = create_animation(
        df,
        output_path,
        args.title,
        args.axis_scale,
        args.frame_ms,
        args.playback_hz,
        args.axis_label_prefix,
    )
    print(f"Read trajectory: {trajectory_path}")
    print(f"Saved 3D animation: {output_path}")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
