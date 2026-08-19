"""Analyze ADS1256 calibration logs using the original DexUMI encoder math.

Accepted input:
  - Text logs from read_serial_text.py containing CH0_raw=... CH7_raw=...
  - CSV files with CH0_raw..CH7_raw columns
  - The older single-channel Uno CSV with raw,voltage columns

Original DexUMI conversion:
  voltage = raw * 5.0 / 0x7FFFFF
  reference_voltage = voltages[-2]  # CH6 for an 8-channel Inspire-style frame
  joint_angle = channel_voltage / reference_voltage * 360
  joint_angles = channels 0..5 only
"""

from __future__ import annotations

import argparse
import csv
import re
from pathlib import Path
from statistics import mean, median


ADC_FULL_SCALE = 0x7FFFFF
CHANNEL_RE = re.compile(r"\bCH([0-7])_raw=(-?\d+)\b")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Summarize ADS1256 movement ranges and DexUMI-style decoded angles."
    )
    parser.add_argument("log_path", help="Path to a text or CSV calibration log")
    parser.add_argument(
        "--reference-channel",
        type=int,
        default=6,
        help="Reference channel used by original Inspire-style DexUMI math. Default: CH6",
    )
    parser.add_argument(
        "--joint-channels",
        default="0,1,2,3,4,5",
        help="Comma-separated channels to decode as joint angles. Default: 0,1,2,3,4,5",
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Only print tables, without interpretation notes.",
    )
    return parser.parse_args()


def raw_to_voltage(raw: int) -> float:
    return float(raw) * 5.0 / ADC_FULL_SCALE


def parse_text_log(path: Path) -> list[list[int]]:
    frames: list[list[int]] = []
    for line in path.read_text(errors="replace").splitlines():
        values: list[int | None] = [None] * 8
        for channel, raw in CHANNEL_RE.findall(line):
            values[int(channel)] = int(raw)
        if all(value is not None for value in values):
            frames.append([int(value) for value in values])
    return frames


def parse_csv_log(path: Path) -> tuple[list[list[int]], bool, list[float] | None]:
    frames: list[list[int]] = []
    single_channel_voltages: list[float] | None = None
    with path.open(newline="", errors="replace") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            return frames, False, None

        channel_fields = [f"CH{i}_raw" for i in range(8)]
        if all(field in reader.fieldnames for field in channel_fields):
            for row in reader:
                try:
                    frames.append([int(float(row[field])) for field in channel_fields])
                except (TypeError, ValueError):
                    continue
            return frames, False, None

        if "raw" in reader.fieldnames:
            if "voltage" in reader.fieldnames:
                single_channel_voltages = []
            for row in reader:
                try:
                    raw = int(float(row["raw"]))
                except (TypeError, ValueError):
                    continue
                frames.append([raw])
                if single_channel_voltages is not None:
                    try:
                        single_channel_voltages.append(float(row["voltage"]))
                    except (TypeError, ValueError):
                        single_channel_voltages.append(raw_to_voltage(raw))
            return frames, True, single_channel_voltages

    return frames, False, None


def load_frames(path: Path) -> tuple[list[list[int]], bool, list[float] | None]:
    if path.suffix.lower() == ".csv":
        frames, single_channel, single_channel_voltages = parse_csv_log(path)
        if frames:
            return frames, single_channel, single_channel_voltages
    return parse_text_log(path), False, None


def format_float(value: float, digits: int = 3) -> str:
    return f"{value:.{digits}f}"


def print_single_channel_summary(frames: list[list[int]], voltages: list[float] | None = None) -> None:
    raws = [frame[0] for frame in frames]
    volts = voltages if voltages is not None else [raw_to_voltage(raw) for raw in raws]
    print("Single-channel log detected; original DexUMI ratio angle needs CH6 reference, so only raw/voltage range is shown.")
    print()
    print("| field | min | median | max | span |")
    print("| --- | ---: | ---: | ---: | ---: |")
    print(
        f"| raw | {min(raws)} | {format_float(median(raws), 1)} | {max(raws)} | {max(raws) - min(raws)} |"
    )
    print(
        f"| voltage | {format_float(min(volts), 4)} | {format_float(median(volts), 4)} | "
        f"{format_float(max(volts), 4)} | {format_float(max(volts) - min(volts), 4)} |"
    )


def print_multi_channel_summary(
    frames: list[list[int]], reference_channel: int, joint_channels: list[int], quiet: bool
) -> None:
    columns = list(zip(*frames))
    volt_columns = [[raw_to_voltage(raw) for raw in channel] for channel in columns]
    ref_values = volt_columns[reference_channel]

    print(f"Frames parsed: {len(frames)}")
    print(f"Original DexUMI reference channel: CH{reference_channel}")
    print()

    print("Raw movement range:")
    print()
    print("| channel | raw min | raw median | raw max | raw span | voltage min | voltage max |")
    print("| --- | ---: | ---: | ---: | ---: | ---: | ---: |")
    for ch, raws in enumerate(columns):
        volts = volt_columns[ch]
        print(
            f"| CH{ch} | {min(raws)} | {format_float(median(raws), 1)} | {max(raws)} | "
            f"{max(raws) - min(raws)} | {format_float(min(volts), 4)} | {format_float(max(volts), 4)} |"
        )

    print()
    print("DexUMI-style decoded joint angle range:")
    print()
    print("| joint channel | angle min deg | angle median deg | angle max deg | angle span deg |")
    print("| --- | ---: | ---: | ---: | ---: |")
    for ch in joint_channels:
        angles = [
            (volt_columns[ch][i] / ref_values[i] * 360.0)
            for i in range(len(frames))
            if ref_values[i] != 0
        ]
        if not angles:
            print(f"| CH{ch} | n/a | n/a | n/a | n/a |")
            continue
        print(
            f"| CH{ch} | {format_float(min(angles), 2)} | {format_float(median(angles), 2)} | "
            f"{format_float(max(angles), 2)} | {format_float(max(angles) - min(angles), 2)} |"
        )

    if quiet:
        return

    spans = [(ch, max(columns[ch]) - min(columns[ch])) for ch in range(len(columns))]
    spans_sorted = sorted(spans, key=lambda item: item[1], reverse=True)
    ref_span = spans[reference_channel][1]
    print()
    print("Interpretation:")
    print(f"- Largest raw movement channels: {', '.join(f'CH{ch} span={span}' for ch, span in spans_sorted[:4])}.")
    print(f"- CH{reference_channel} is treated as the DexUMI reference, not a joint, so it should ideally stay fairly stable.")
    if ref_span > 100000:
        print(f"- CH{reference_channel} moved by {ref_span} raw counts; if that was an encoder, the channel mapping/reference choice is wrong.")
    print("- Original DexUMI keeps decoded joint angles for CH0..CH5 and drops CH6/CH7.")


def main() -> int:
    args = parse_args()
    path = Path(args.log_path)
    if not path.exists():
        raise SystemExit(f"Log file not found: {path}")

    joint_channels = [int(part.strip()) for part in args.joint_channels.split(",") if part.strip()]
    frames, single_channel, single_channel_voltages = load_frames(path)
    if not frames:
        raise SystemExit(
            "No frames found. Expected lines with CH0_raw=... CH7_raw=... or CSV columns CH0_raw..CH7_raw."
        )

    if single_channel or len(frames[0]) == 1:
        print_single_channel_summary(frames, single_channel_voltages)
    else:
        print_multi_channel_summary(frames, args.reference_channel, joint_channels, args.quiet)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
