#!/usr/bin/env python3
"""Log Arduino serial CSV output with host timestamps."""

from __future__ import annotations

import argparse
import csv
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from project_runtime import configure_matplotlib_cache, conda_install_hint


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Log Arduino serial data to CSV with host timestamps."
    )
    parser.add_argument("--port", required=True, help="Serial port, for example COM5.")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate.")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("encoder_log.csv"),
        help="Output CSV path.",
    )
    parser.add_argument(
        "--plot",
        action="store_true",
        help="Show a live plot of numeric columns if matplotlib is installed.",
    )
    return parser.parse_args()


def utc_timestamp() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def split_serial_csv(line: str) -> list[str]:
    return [part.strip() for part in line.strip().split(",")]


def numeric_values(fields: Iterable[str]) -> list[float]:
    values: list[float] = []
    for field in fields:
        try:
            values.append(float(field))
        except ValueError:
            continue
    return values


def looks_like_header(fields: list[str]) -> bool:
    for field in fields:
        try:
            float(field)
        except ValueError:
            return True
    return False


class LivePlot:
    def __init__(self, enabled: bool) -> None:
        self.enabled = enabled
        self.plt = None
        self.lines = []
        self.x_values: list[int] = []
        self.y_values: list[list[float]] = []

        if not enabled:
            return

        try:
            configure_matplotlib_cache()
            import matplotlib.pyplot as plt
        except ImportError as exc:
            raise SystemExit(
                "--plot requested, but matplotlib is not installed. "
                f"{conda_install_hint('matplotlib')}, or run without --plot."
            ) from exc

        self.plt = plt
        plt.ion()
        plt.figure("DexUMI encoder serial data")
        plt.xlabel("sample")
        plt.ylabel("value")

    def update(self, values: list[float]) -> None:
        if not self.enabled or self.plt is None or not values:
            return

        self.x_values.append(len(self.x_values))

        if not self.y_values:
            self.y_values = [[] for _ in values]
            self.lines = [
                self.plt.plot([], [], label=f"col{i + 1}")[0]
                for i in range(len(values))
            ]
            self.plt.legend(loc="upper right")

        for index, value in enumerate(values[: len(self.y_values)]):
            self.y_values[index].append(value)

        window = 500
        x_window = self.x_values[-window:]
        for index, line in enumerate(self.lines):
            line.set_data(x_window, self.y_values[index][-window:])

        axes = self.plt.gca()
        axes.relim()
        axes.autoscale_view()
        self.plt.pause(0.001)


def main() -> int:
    args = parse_args()

    try:
        import serial
    except ImportError as exc:
        raise SystemExit(conda_install_hint("pyserial")) from exc

    args.output.parent.mkdir(parents=True, exist_ok=True)
    plot = LivePlot(args.plot)

    print(f"Opening {args.port} at {args.baud} baud.")
    print(f"Writing CSV to {args.output}")
    print("Press Ctrl+C to stop.")

    with serial.Serial(args.port, args.baud, timeout=1) as ser, args.output.open(
        "w", newline="", encoding="utf-8"
    ) as output_file:
        writer = csv.writer(output_file)
        header_written = False

        while True:
            raw_line = ser.readline().decode("utf-8", errors="replace").strip()
            if not raw_line:
                continue

            fields = split_serial_csv(raw_line)

            if not header_written and looks_like_header(fields):
                writer.writerow(["host_utc"] + fields)
                header_written = True
                print(raw_line)
                continue

            if not header_written:
                writer.writerow(["host_utc"] + [f"value{i + 1}" for i in range(len(fields))])
                header_written = True

            writer.writerow([utc_timestamp()] + fields)
            output_file.flush()
            print(raw_line)
            plot.update(numeric_values(fields))

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nLogging stopped.")
        raise SystemExit(0)
