#!/usr/bin/env python3
"""Check a converted LeRobot dataset against the raw episode it was made from.

    verify_dataset.py local/g1_insulation_push  <staged raw episode folder>

Compares frame count, state vector and action vector (first / middle / last frame) and
checks that an image decodes. Run with the LeRobot Python (see config: G1_LEROBOT_PYTHON).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from g1kit import settings  # noqa: E402

os.environ.setdefault("HF_LEROBOT_HOME", str(settings.LEROBOT_HOME))
os.environ.setdefault("HF_HUB_OFFLINE", "1")

PARTS = ("left_arm", "right_arm", "left_ee", "right_ee")  # order used by the converter
TOLERANCE = 1e-5


def _vector(frame: dict, key: str) -> np.ndarray:
    return np.concatenate([frame[key][part]["qpos"] for part in PARTS]).astype(np.float32)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("repo_id")
    parser.add_argument("raw_episode", type=Path, help="folder of the dataset's FIRST episode (raw)")
    args = parser.parse_args()

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    dataset = LeRobotDataset(args.repo_id)
    raw = json.loads((args.raw_episode / "data.json").read_text())["data"]
    length = dataset.meta.episodes[0]["length"]
    checks = {"episode length": length == len(raw)}
    for index in (0, len(raw) // 2, len(raw) - 1):
        item = dataset[index]
        checks[f"state @{index}"] = np.allclose(item["observation.state"].numpy(), _vector(raw[index], "states"), atol=TOLERANCE)
        checks[f"action @{index}"] = np.allclose(item["action"].numpy(), _vector(raw[index], "actions"), atol=TOLERANCE)
    image_key = next(key for key in dataset.features if "image" in key)
    checks["image decodes"] = tuple(dataset[0][image_key].shape) == (3, 480, 640)

    print(f"{args.repo_id}: {dataset.num_episodes} episode(s), {dataset.num_frames} frames, {dataset.fps} fps")
    for name, ok in checks.items():
        print(f"  {'OK  ' if ok else 'FAIL'} {name}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
