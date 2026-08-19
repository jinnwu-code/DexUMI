"""Live 0..1000 scaled encoder monitor for the STM32 ADS1256 scanner.

Example:
    python joint_encoder\\scripts\\live_ads1256_scaled_monitor.py ^
        --port COM7 --baud 230400 ^
        --calibration joint_encoder\\calibration\\ads1256_encoder_calibration_0_1000.json

Close the plot window or press Ctrl+C to stop.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import threading
import time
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
        description="Live 0..1000 scaled monitor for ADS1256 CH0_raw..CH7_raw serial output."
    )
    parser.add_argument("--port", required=True, help="STM32 virtual COM port, for example COM7")
    parser.add_argument("--baud", type=int, default=230400, help="Serial baud rate")
    parser.add_argument("--timeout", type=float, default=0.1, help="Serial read timeout in seconds")
    parser.add_argument(
        "--calibration",
        default="joint_encoder/calibration/ads1256_encoder_calibration_0_1000.json",
        help="Calibration JSON created by decode_ads1256_scaled.py",
    )
    parser.add_argument(
        "--channels",
        default="0,1,2,3,4,5",
        help="Comma-separated channels to display. Default: 0,1,2,3,4,5.",
    )
    parser.add_argument(
        "--invert",
        default="",
        help="Comma-separated channels to invert in the display.",
    )
    parser.add_argument(
        "--plot-interval",
        type=float,
        default=0.02,
        help="Plot refresh interval in seconds. 0.02 is about 50 Hz.",
    )
    parser.add_argument(
        "--no-clip",
        action="store_true",
        help="Allow displayed values below 0 or above 1000 if raw exceeds calibration range.",
    )
    return parser.parse_args()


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


def parse_channels(line: str) -> list[int] | None:
    values: list[int | None] = [None] * 8
    for channel, raw in CHANNEL_RE.findall(line):
        values[int(channel)] = int(raw)
    if any(value is None for value in values):
        return None
    return [int(value) for value in values]


def load_calibration(path: str) -> dict:
    with Path(path).open(encoding="utf-8") as f:
        return json.load(f)


def scale_raw(raw: int, entry: dict, invert: bool | None, clip: bool) -> int:
    raw_min = float(entry["raw_min"])
    raw_max = float(entry["raw_max"])
    span = raw_max - raw_min
    scaled = 0.0 if span == 0 else (float(raw) - raw_min) / span * 1000.0
    should_invert = bool(entry.get("invert", False)) if invert is None else invert
    if should_invert:
        scaled = 1000.0 - scaled
    if clip:
        scaled = max(0.0, min(1000.0, scaled))
    return int(round(scaled))


def decode_scaled(
    raw_values: list[int],
    calibration: dict,
    channels: list[int],
    invert_channels: set[int],
    clip: bool,
) -> list[int]:
    scaled: list[int] = []
    entries = calibration["channels"]
    for channel in channels:
        entry = entries.get(str(channel))
        if entry is None:
            raise KeyError(f"CH{channel} is missing from calibration JSON.")
        invert = channel in invert_channels if invert_channels else None
        scaled.append(scale_raw(raw_values[channel], entry, invert, clip))
    return scaled


def main() -> int:
    args = parse_args()
    channels = parse_channel_list(args.channels)
    invert_channels = set(parse_channel_list(args.invert))
    calibration = load_calibration(args.calibration)
    labels = [f"CH{channel}" for channel in channels]

    current_scaled = [0] * len(channels)
    current_raw = [0] * 8
    state_lock = threading.Lock()
    stop_event = threading.Event()
    latest_values: list[int] | None = None
    latest_status = "??"
    latest_count = 0
    serial_error: str | None = None
    serial_ref: serial.Serial | None = None

    plt.ioff()
    fig, ax = plt.subplots(1, 1, figsize=(10, 5))
    fig.canvas.manager.set_window_title("DexUMI ADS1256 Scaled Encoder Monitor")

    def request_stop(_event=None) -> None:
        stop_event.set()
        if serial_ref is not None:
            try:
                serial_ref.cancel_read()
            except (AttributeError, serial.SerialException, OSError):
                pass

    fig.canvas.mpl_connect("close_event", request_stop)

    bars = ax.bar(labels, current_scaled, color="#2563eb")
    value_texts = [
        ax.text(index, 15, "0", ha="center", va="bottom", color="white", fontsize=10)
        for index in range(len(channels))
    ]
    info_text = ax.text(0.01, 0.97, "", transform=ax.transAxes, va="top")

    ax.set_title("DexUMI Encoder Values")
    ax.set_ylabel("scaled value")
    ax.set_ylim(0, 1000)
    ax.set_yticks([0, 250, 500, 750, 1000])
    ax.grid(axis="y", alpha=0.25)

    print(f"Opening {args.port} at {args.baud} baud.")
    print(f"Using calibration: {args.calibration}")
    print("Close the plot window or press Ctrl+C to stop.")

    def serial_worker() -> None:
        nonlocal latest_values, latest_status, latest_count, serial_error, serial_ref

        try:
            with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
                serial_ref = ser
                time.sleep(0.5)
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
                        latest_count += 1
                        if match:
                            latest_status = match.group(1).upper()
        except serial.SerialException as exc:
            serial_error = str(exc)
            stop_event.set()
        finally:
            serial_ref = None

    reader = threading.Thread(target=serial_worker, name="ads1256-scaled-reader", daemon=True)

    try:
        reader.start()
        last_seen_count = 0

        def update_plot() -> bool:
            nonlocal current_scaled, current_raw, last_seen_count

            if serial_error:
                request_stop()
                plt.close(fig)
                return False

            if stop_event.is_set() or not plt.fignum_exists(fig.number):
                return False

            with state_lock:
                values = list(latest_values) if latest_values is not None else None
                status = latest_status
                sample_count = latest_count

            if values is not None and sample_count != last_seen_count:
                current_raw = values
                current_scaled = decode_scaled(
                    values,
                    calibration,
                    channels,
                    invert_channels,
                    not args.no_clip,
                )
                last_seen_count = sample_count

            for bar, text, channel, value in zip(bars, value_texts, channels, current_scaled):
                bar.set_height(value)
                if value < 100:
                    bar.set_color("#60a5fa")
                elif value > 900:
                    bar.set_color("#f97316")
                else:
                    bar.set_color("#2563eb")
                text.set_text(str(value))
                text.set_y(max(20, min(970, value - 45 if value > 80 else value + 20)))
                text.set_color("white" if value > 100 else "black")

            raw_short = " ".join(f"CH{channel}={current_raw[channel]}" for channel in channels)
            info_text.set_text(f"STATUS=0x{status}  samples={sample_count}  {raw_short}")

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
