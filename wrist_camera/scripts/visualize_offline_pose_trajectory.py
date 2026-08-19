#!/usr/bin/env python3
"""Visualize offline wrist-camera pose tracking output.

Reads the `trajectory.csv` produced by `offline_rgbd_odometry_from_recording.py`
and saves a self-contained HTML/SVG overview. This intentionally avoids
matplotlib so the report works even when native plotting backends are unstable.
"""

from __future__ import annotations

import argparse
import csv
import html
import json
import math
from pathlib import Path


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
        help="Output HTML or SVG path. Default: <trajectory folder>/trajectory_overview.html.",
    )
    parser.add_argument(
        "--title",
        default="Offline Wrist Camera Pose Track",
        help="Plot title.",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="Print the output path. Open the HTML file manually in a browser.",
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

    output_path = args.output.resolve() if args.output else trajectory_path.parent / "trajectory_overview.html"
    output_path.parent.mkdir(parents=True, exist_ok=True)
    return trajectory_path, output_path


def parse_float(row: dict[str, str], key: str, default: float = 0.0) -> float:
    value = row.get(key, "")
    if value == "":
        return default
    try:
        return float(value)
    except ValueError:
        return default


def parse_int(row: dict[str, str], key: str, default: int = 0) -> int:
    value = row.get(key, "")
    if value == "":
        return default
    try:
        return int(float(value))
    except ValueError:
        return default


def parse_bool(row: dict[str, str], key: str, default: bool = True) -> bool:
    value = row.get(key, "")
    if value == "":
        return default
    return value.strip().lower() in {"1", "true", "yes", "ok"}


def load_rows(trajectory_path: Path) -> list[dict[str, object]]:
    with trajectory_path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        rows = []
        for raw in reader:
            rows.append(
                {
                    "timestamp_s": parse_float(raw, "timestamp_s"),
                    "frame_index": parse_int(raw, "frame_index", len(rows)),
                    "success": parse_bool(raw, "success"),
                    "matches": parse_float(raw, "matches"),
                    "inliers": parse_float(raw, "inliers"),
                    "tx_m": parse_float(raw, "tx_m"),
                    "ty_m": parse_float(raw, "ty_m"),
                    "tz_m": parse_float(raw, "tz_m"),
                }
            )
    if not rows:
        raise SystemExit(f"No rows found in trajectory file: {trajectory_path}")
    return rows


def col(rows: list[dict[str, object]], key: str) -> list[float]:
    return [float(row[key]) for row in rows]


def summarize(rows: list[dict[str, object]]) -> dict[str, object]:
    x = col(rows, "tx_m")
    y = col(rows, "ty_m")
    z = col(rows, "tz_m")
    success_rate = sum(1 for row in rows if bool(row["success"])) / len(rows)
    displacement = [
        math.sqrt((xi - x[0]) ** 2 + (yi - y[0]) ** 2 + (zi - z[0]) ** 2)
        for xi, yi, zi in zip(x, y, z)
    ]
    return {
        "samples": int(len(rows)),
        "success_rate": success_rate,
        "x_range_m": [min(x), max(x)],
        "y_range_m": [min(y), max(y)],
        "z_range_m": [min(z), max(z)],
        "final_xyz_m": [float(x[-1]), float(y[-1]), float(z[-1])],
        "max_displacement_m": max(displacement),
    }


def bounds(values: list[float], pad_fraction: float = 0.08) -> tuple[float, float]:
    lo = min(values)
    hi = max(values)
    span = hi - lo
    if not math.isfinite(span) or span <= 0:
        center = (lo + hi) / 2.0
        return center - 0.001, center + 0.001
    pad = span * pad_fraction
    return lo - pad, hi + pad


def scale_points(
    xs: list[float],
    ys: list[float],
    xlim: tuple[float, float],
    ylim: tuple[float, float],
    left: float,
    top: float,
    width: float,
    height: float,
) -> str:
    x0, x1 = xlim
    y0, y1 = ylim
    points = []
    for x, y in zip(xs, ys):
        px = left + (x - x0) / (x1 - x0) * width
        py = top + height - (y - y0) / (y1 - y0) * height
        points.append(f"{px:.1f},{py:.1f}")
    return " ".join(points)


def svg_panel(
    x_series: list[list[float]],
    y_series: list[list[float]],
    labels: list[str],
    colors: list[str],
    title: str,
    xlabel: str,
    ylabel: str,
    left: float,
    top: float,
    width: float,
    height: float,
) -> str:
    plot_left = left + 58
    plot_top = top + 42
    plot_width = width - 78
    plot_height = height - 76
    all_x = [v for series in x_series for v in series]
    all_y = [v for series in y_series for v in series]
    xlim = bounds(all_x)
    ylim = bounds(all_y)

    parts = [
        f'<rect x="{left}" y="{top}" width="{width}" height="{height}" rx="8" fill="#ffffff" stroke="#d5d7db"/>',
        f'<text x="{left + 16}" y="{top + 25}" font-size="16" font-weight="700">{html.escape(title)}</text>',
        f'<rect x="{plot_left}" y="{plot_top}" width="{plot_width}" height="{plot_height}" fill="#fbfbfc" stroke="#e1e3e6"/>',
    ]
    for i in range(1, 4):
        gx = plot_left + plot_width * i / 4
        gy = plot_top + plot_height * i / 4
        parts.append(f'<line x1="{gx:.1f}" y1="{plot_top}" x2="{gx:.1f}" y2="{plot_top + plot_height}" stroke="#edf0f2"/>')
        parts.append(f'<line x1="{plot_left}" y1="{gy:.1f}" x2="{plot_left + plot_width}" y2="{gy:.1f}" stroke="#edf0f2"/>')

    for xs, ys, label, color in zip(x_series, y_series, labels, colors):
        points = scale_points(xs, ys, xlim, ylim, plot_left, plot_top, plot_width, plot_height)
        parts.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2.2"/>')
        sx, sy = scale_points([xs[0]], [ys[0]], xlim, ylim, plot_left, plot_top, plot_width, plot_height).split(",")
        ex, ey = scale_points([xs[-1]], [ys[-1]], xlim, ylim, plot_left, plot_top, plot_width, plot_height).split(",")
        parts.append(f'<circle cx="{sx}" cy="{sy}" r="4" fill="#2ca02c"><title>{html.escape(label)} start</title></circle>')
        parts.append(f'<circle cx="{ex}" cy="{ey}" r="4" fill="#d62728"><title>{html.escape(label)} end</title></circle>')

    parts.append(f'<text x="{plot_left}" y="{top + height - 16}" font-size="11" fill="#555">{html.escape(xlabel)}</text>')
    parts.append(f'<text x="{left + 10}" y="{plot_top + 14}" font-size="11" fill="#555">{html.escape(ylabel)}</text>')
    parts.append(f'<text x="{plot_left}" y="{plot_top + plot_height + 16}" font-size="10" fill="#777">{xlim[0]:.4g} to {xlim[1]:.4g}</text>')
    parts.append(f'<text x="{left + 8}" y="{plot_top + plot_height}" font-size="10" fill="#777" transform="rotate(-90 {left + 8} {plot_top + plot_height})">{ylim[0]:.4g} to {ylim[1]:.4g}</text>')

    legend_x = left + width - 145
    legend_y = top + 24
    for i, (label, color) in enumerate(zip(labels, colors)):
        y = legend_y + i * 18
        parts.append(f'<line x1="{legend_x}" y1="{y}" x2="{legend_x + 22}" y2="{y}" stroke="{color}" stroke-width="3"/>')
        parts.append(f'<text x="{legend_x + 28}" y="{y + 4}" font-size="11" fill="#333">{html.escape(label)}</text>')
    return "\n".join(parts)


def render_report(rows: list[dict[str, object]], output_path: Path, title: str) -> dict[str, object]:
    t = col(rows, "timestamp_s")
    frame = col(rows, "frame_index")
    x = col(rows, "tx_m")
    y = col(rows, "ty_m")
    z = col(rows, "tz_m")
    matches = col(rows, "matches")
    inliers = col(rows, "inliers")
    summary = summarize(rows)

    width = 1240
    height = 880
    panels = [
        svg_panel([x], [y], ["XY"], ["#1f77b4"], "XY projection", "x (m)", "y (m)", 20, 95, 590, 330),
        svg_panel([x, y], [z, z], ["XZ", "YZ"], ["#9467bd", "#ff7f0e"], "Vertical projections", "x/y (m)", "z (m)", 630, 95, 590, 330),
        svg_panel([t, t, t], [x, y, z], ["x", "y", "z"], ["#1f77b4", "#2ca02c", "#d62728"], "Translation over time", "time (s)", "translation (m)", 20, 445, 590, 330),
        svg_panel([frame, frame], [matches, inliers], ["matches", "3D/inliers"], ["#17becf", "#bcbd22"], "Tracking diagnostics", "frame index", "count", 630, 445, 590, 330),
    ]
    summary_text = (
        f"samples={summary['samples']} | success={summary['success_rate']:.3f} | "
        f"final xyz={summary['final_xyz_m'][0]:.4g}, {summary['final_xyz_m'][1]:.4g}, "
        f"{summary['final_xyz_m'][2]:.4g} m | max displacement={summary['max_displacement_m']:.4g} m"
    )
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">
  <rect width="100%" height="100%" fill="#f4f6f8"/>
  <text x="24" y="38" font-size="24" font-weight="800" fill="#18202a">{html.escape(title)}</text>
  <text x="24" y="66" font-size="13" fill="#45515f">{html.escape(summary_text)}</text>
  {chr(10).join(panels)}
</svg>'''

    if output_path.suffix.lower() == ".svg":
        output_path.write_text(svg, encoding="utf-8")
    else:
        body = f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>{html.escape(title)}</title>
  <style>
    body {{ margin: 0; background: #f4f6f8; font-family: Arial, sans-serif; }}
    .wrap {{ padding: 18px; }}
    svg {{ max-width: 100%; height: auto; box-shadow: 0 2px 14px rgba(0,0,0,0.08); }}
  </style>
</head>
<body>
  <div class="wrap">
    {svg}
  </div>
</body>
</html>
"""
        output_path.write_text(body, encoding="utf-8")
    return summary


def main() -> int:
    args = parse_args()
    trajectory_path, output_path = resolve_paths(args)
    rows = load_rows(trajectory_path)
    summary = render_report(rows, output_path, args.title)

    summary_path = output_path.with_suffix(".summary.json")
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print(f"Read trajectory: {trajectory_path}")
    print(f"Saved trajectory report: {output_path}")
    print(f"Saved report summary: {summary_path}")
    if args.show:
        print(f"Open this file in a browser: {output_path}")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
