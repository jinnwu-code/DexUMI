"""Live ADS1256 channel monitor for the STM32 AIN0-AIN7 scanner.

Example:
    python joint_encoder\\scripts\\live_ads1256_histogram.py --port COM7

The plot shows current CH0..CH7 raw values and the change from the baseline
captured at startup. Close the plot window or press Ctrl+C to stop.
"""

from __future__ import annotations

import argparse
import re
import sys
import threading
import time
from collections import deque
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from project_runtime import configure_matplotlib_cache, conda_install_hint

try:
    import serial
except ImportError as exc:
    raise SystemExit(conda_install_hint("pyserial")) from exc

try:
    configure_matplotlib_cache()
    import matplotlib.pyplot as plt
except ImportError as exc:
    raise SystemExit(conda_install_hint("matplotlib")) from exc


CHANNEL_RE = re.compile(r"\bCH([0-7])_raw=(-?\d+)\b")
STATUS_RE = re.compile(r"\bSTATUS=0x([0-9A-Fa-f]{2})\b")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Live histogram/bar monitor for ADS1256 CH0_raw..CH7_raw serial output."
    )
    parser.add_argument("--port", required=True, help="STM32 virtual COM port, for example COM7")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--timeout", type=float, default=0.1, help="Serial read timeout in seconds")
    parser.add_argument(
        "--baseline-samples",
        type=int,
        default=5,
        help="Number of first valid samples averaged to form the delta baseline",
    )
    parser.add_argument(
        "--history",
        type=int,
        default=120,
        help="Number of recent samples used for min/max text",
    )
    parser.add_argument(
        "--ylim",
        type=float,
        default=8400000.0,
        help="Fixed absolute y-axis limit for raw counts. ADS1256 full scale is about 8388607.",
    )
    parser.add_argument(
        "--delta-ylim",
        type=float,
        default=1000000.0,
        help="Fixed absolute y-axis limit for delta counts.",
    )
    parser.add_argument(
        "--plot-interval",
        type=float,
        default=0.02,
        help="Plot refresh interval in seconds. 0.02 is about 50 Hz.",
    )
    return parser.parse_args()


def parse_channels(line: str) -> list[int] | None:
    values: list[int | None] = [None] * 8
    for channel, raw in CHANNEL_RE.findall(line):
        values[int(channel)] = int(raw)
    if any(value is None for value in values):
        return None
    return [int(value) for value in values]


def main() -> int:
    args = parse_args()

    baseline_samples: list[list[int]] = []
    baseline: list[float] | None = None
    visible_channels = list(range(6))
    current = [0] * 8
    history: deque[list[int]] = deque(maxlen=args.history)
    labels = [f"CH{i}" for i in visible_channels]
    state_lock = threading.Lock()
    stop_event = threading.Event()
    latest_values: list[int] | None = None
    latest_line = ""
    latest_status = "??"
    latest_count = 0
    serial_error: str | None = None
    serial_ref: serial.Serial | None = None

    plt.ioff()
    fig, (ax_raw, ax_delta) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.canvas.manager.set_window_title("DexUMI ADS1256 Live Channel Monitor")
    def request_stop(_event=None) -> None:
        stop_event.set()
        if serial_ref is not None:
            try:
                serial_ref.cancel_read()
            except (AttributeError, serial.SerialException, OSError):
                pass

    fig.canvas.mpl_connect("close_event", request_stop)

    raw_bars = ax_raw.bar(labels, [current[ch] for ch in visible_channels], color="#3b82f6")
    delta_bars = ax_delta.bar(labels, [current[ch] for ch in visible_channels], color="#10b981")
    raw_text = ax_raw.text(0.01, 0.95, "", transform=ax_raw.transAxes, va="top")
    delta_text = ax_delta.text(0.01, 0.95, "", transform=ax_delta.transAxes, va="top")

    ax_raw.set_title("ADS1256 Raw Counts")
    ax_raw.set_ylabel("raw")
    ax_raw.set_ylim(-args.ylim, args.ylim)
    ax_raw.axhline(0, color="black", linewidth=0.8)
    ax_raw.grid(axis="y", alpha=0.25)

    ax_delta.set_title("Delta From Startup Baseline")
    ax_delta.set_ylabel("delta raw")
    ax_delta.set_xlabel("channel")
    ax_delta.set_ylim(-args.delta_ylim, args.delta_ylim)
    ax_delta.axhline(0, color="black", linewidth=0.8)
    ax_delta.grid(axis="y", alpha=0.25)

    print(f"Opening {args.port} at {args.baud} baud.")
    print("Close the plot window or press Ctrl+C to stop.")
    print("Move one encoder at a time; the channel with the largest delta is the mapped channel.")

    def serial_worker() -> None:
        nonlocal latest_values, latest_line, latest_status, latest_count, serial_error, serial_ref

        try:
            with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
                serial_ref = ser
                time.sleep(1.5)
                ser.reset_input_buffer()
                while not stop_event.is_set():
                    data = ser.readline()
                    if not data:
                        continue

                    line = data.decode(errors="replace").strip()
                    values = parse_channels(line)
                    if values is None:
                        continue

                    match = STATUS_RE.search(line)
                    with state_lock:
                        latest_values = values
                        latest_line = line
                        latest_count += 1
                        if match:
                            latest_status = match.group(1).upper()
        except serial.SerialException as exc:
            serial_error = str(exc)
            stop_event.set()
        finally:
            serial_ref = None

    reader = threading.Thread(target=serial_worker, name="ads1256-serial-reader", daemon=True)

    try:
        reader.start()
        last_seen_count = 0

        def update_plot() -> bool:
            nonlocal baseline, current, last_seen_count

            if serial_error:
                request_stop()
                plt.close(fig)
                return False

            if stop_event.is_set() or not plt.fignum_exists(fig.number):
                return False

            with state_lock:
                values = list(latest_values) if latest_values is not None else None
                line = latest_line
                status = latest_status
                sample_count = latest_count

            if values is not None and sample_count != last_seen_count:
                current = values
                history.append(values)
                last_seen_count = sample_count

                if baseline is None:
                    baseline_samples.append(values)
                    if len(baseline_samples) >= args.baseline_samples:
                        baseline = [
                            sum(sample[ch] for sample in baseline_samples) / len(baseline_samples)
                            for ch in range(8)
                        ]

            deltas = [0.0] * 8 if baseline is None else [
                current[ch] - baseline[ch] for ch in range(8)
            ]

            visible_current = [current[ch] for ch in visible_channels]
            visible_deltas = [deltas[ch] for ch in visible_channels]

            for bar, value in zip(raw_bars, visible_current):
                bar.set_height(value)
                bar.set_color("#ef4444" if abs(value) > args.ylim * 0.9 else "#3b82f6")

            max_abs_delta = max((abs(value) for value in visible_deltas), default=0.0)
            for bar, value in zip(delta_bars, visible_deltas):
                bar.set_height(value)
                bar.set_color("#f97316" if abs(value) == max_abs_delta and max_abs_delta > 0 else "#10b981")

            if history:
                mins = [min(sample[ch] for sample in history) for ch in range(8)]
                maxs = [max(sample[ch] for sample in history) for ch in range(8)]
                spans = [maxs[ch] - mins[ch] for ch in visible_channels]
                active_ch = max(visible_channels, key=lambda ch: abs(deltas[ch]))
                raw_text.set_text(
                    f"STATUS=0x{status}  active_delta=CH{active_ch}  "
                    f"samples={sample_count}"
                )
                delta_text.set_text(
                    f"recent spans CH0-CH5={spans}"
                )

            fig.canvas.draw_idle()
            return True

        interval_ms = max(1, int(args.plot_interval * 1000))
        timer = fig.canvas.new_timer(interval=interval_ms)
        timer.add_callback(update_plot)
        timer.start()
        plt.show(block=True)

    except KeyboardInterrupt:
        print("\nStopped.")
        request_stop()
    except serial.SerialException as exc:
        serial_error = str(exc)
    finally:
        request_stop()
        reader.join(timeout=1.0)
        if plt.fignum_exists(fig.number):
            plt.close(fig)

    if serial_error:
        print(f"Serial error: {serial_error}", file=sys.stderr)
        print("Close any other serial monitor using the same COM port.", file=sys.stderr)
        return 2

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
