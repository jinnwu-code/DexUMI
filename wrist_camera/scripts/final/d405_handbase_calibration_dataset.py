#!/usr/bin/env python3
"""Read and write D405 raw-odometry to hand-base calibration datasets."""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable

import numpy as np


REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_DATASET_ROOT = REPO_ROOT / "wrist_camera" / "calibration_datasets" / "d405_handbase"


@dataclass
class EpisodeData:
    episode_dir: Path
    samples: list[dict]
    raw_camera_poses: np.ndarray
    hand_base_world_poses: np.ndarray
    hand_base_relative_poses: np.ndarray
    joints: np.ndarray


def make_session_dir(root: Path = DEFAULT_DATASET_ROOT, session_name: str | None = None) -> Path:
    if session_name is None:
        session_name = "d405_handbase_calib_" + datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = root / session_name
    (session_dir / "episodes").mkdir(parents=True, exist_ok=False)
    metadata = {
        "dataset_format": "d405_handbase_calibration_v1",
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "pose_conventions": {
            "raw_camera": "C0_T_Ct, D405 raw odometry reset to identity at episode start",
            "hand_base_world": "W_T_Ht from IsaacLab openarm_right_hand_base_link",
            "hand_base_relative": "H0_T_Ht = inv(W_T_H0) @ W_T_Ht",
        },
    }
    write_json(session_dir / "metadata.json", metadata)
    return session_dir


def next_episode_dir(session_dir: Path) -> Path:
    episodes_root = session_dir / "episodes"
    episodes_root.mkdir(parents=True, exist_ok=True)
    existing = sorted(p for p in episodes_root.glob("episode_*") if p.is_dir())
    episode_dir = episodes_root / f"episode_{len(existing):03d}"
    episode_dir.mkdir(parents=False, exist_ok=False)
    return episode_dir


def write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str) + "\n", encoding="utf-8")


def flatten_pose(prefix: str, pose: np.ndarray) -> dict[str, float]:
    pose = np.asarray(pose, dtype=np.float64).reshape(4, 4)
    return {f"{prefix}_{index}": float(value) for index, value in enumerate(pose.reshape(-1))}


def save_episode(
    session_dir: Path,
    rows: list[dict],
    raw_camera_poses: Iterable[np.ndarray],
    hand_base_world_poses: Iterable[np.ndarray],
    hand_base_relative_poses: Iterable[np.ndarray],
    joints: Iterable[np.ndarray],
    events: list[dict] | None = None,
) -> Path:
    episode_dir = next_episode_dir(session_dir)
    raw = np.stack([np.asarray(p, dtype=np.float64).reshape(4, 4) for p in raw_camera_poses], axis=0)
    hand_world = np.stack([np.asarray(p, dtype=np.float64).reshape(4, 4) for p in hand_base_world_poses], axis=0)
    hand_rel = np.stack([np.asarray(p, dtype=np.float64).reshape(4, 4) for p in hand_base_relative_poses], axis=0)
    joints_array = np.stack([np.asarray(q, dtype=np.float64).reshape(-1) for q in joints], axis=0)
    if not (len(rows) == raw.shape[0] == hand_world.shape[0] == hand_rel.shape[0] == joints_array.shape[0]):
        raise ValueError("Episode arrays and rows must have the same length.")

    np.save(episode_dir / "raw_camera_poses.npy", raw)
    np.save(episode_dir / "hand_base_world_poses.npy", hand_world)
    np.save(episode_dir / "hand_base_relative_poses.npy", hand_rel)
    np.save(episode_dir / "joints.npy", joints_array)

    csv_rows: list[dict] = []
    for index, row in enumerate(rows):
        out = dict(row)
        out.update(flatten_pose("raw_camera_pose", raw[index]))
        out.update(flatten_pose("hand_base_world_pose", hand_world[index]))
        out.update(flatten_pose("hand_base_relative_pose", hand_rel[index]))
        csv_rows.append(out)
    write_rows_csv(episode_dir / "samples.csv", csv_rows)

    write_json(
        episode_dir / "episode_info.json",
        {
            "sample_count": int(raw.shape[0]),
            "raw_camera_poses": "raw_camera_poses.npy",
            "hand_base_world_poses": "hand_base_world_poses.npy",
            "hand_base_relative_poses": "hand_base_relative_poses.npy",
            "joints": "joints.npy",
            "samples": "samples.csv",
        },
    )
    if events is not None:
        with (episode_dir / "events.jsonl").open("w", encoding="utf-8") as f:
            for event in events:
                f.write(json.dumps(event, default=str) + "\n")
    return episode_dir


def write_rows_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fieldnames: list[str] = []
    seen = set()
    for row in rows:
        for key in row:
            if key not in seen:
                seen.add(key)
                fieldnames.append(key)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def read_rows_csv(path: Path) -> list[dict]:
    with path.open("r", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def load_episode(episode_dir: Path) -> EpisodeData:
    return EpisodeData(
        episode_dir=episode_dir,
        samples=read_rows_csv(episode_dir / "samples.csv"),
        raw_camera_poses=np.load(episode_dir / "raw_camera_poses.npy"),
        hand_base_world_poses=np.load(episode_dir / "hand_base_world_poses.npy"),
        hand_base_relative_poses=np.load(episode_dir / "hand_base_relative_poses.npy"),
        joints=np.load(episode_dir / "joints.npy"),
    )


def iter_episodes(dataset_dir: Path) -> Iterable[EpisodeData]:
    episodes_root = dataset_dir / "episodes"
    if not episodes_root.exists():
        raise FileNotFoundError(f"Dataset has no episodes folder: {episodes_root}")
    for episode_dir in sorted(episodes_root.glob("episode_*")):
        if episode_dir.is_dir():
            yield load_episode(episode_dir)


def inspect_dataset(dataset_dir: Path) -> dict:
    episodes = list(iter_episodes(dataset_dir))
    sample_counts = [int(ep.raw_camera_poses.shape[0]) for ep in episodes]
    return {
        "dataset_dir": str(dataset_dir),
        "episode_count": len(episodes),
        "sample_count": int(sum(sample_counts)),
        "episode_sample_counts": sample_counts,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path, help="Dataset session directory to inspect.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    print(json.dumps(inspect_dataset(args.dataset.resolve()), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

