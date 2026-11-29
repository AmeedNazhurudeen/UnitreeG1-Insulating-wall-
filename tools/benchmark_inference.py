#!/usr/bin/env python3
"""Measure how long one ACT inference takes on this laptop's GPU.

    benchmark_inference.py <path to pretrained_model folder>

ACT predicts a chunk of actions in one forward pass, then replays them, so the cost that
matters for real-time control is one forward pass: it must fit in 1/30 s = 33 ms.
Run with the LeRobot Python (see config: G1_LEROBOT_PYTHON).
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from g1kit import settings  # noqa: E402

os.environ.setdefault("HF_HUB_OFFLINE", "1")

STATE_DIM = 26                 # 2 arms x 7 + 2 hands x 6
IMAGE_SHAPE = (3, 480, 640)
WARMUP_RUNS = 3
TIMED_RUNS = 30
BUDGET_MS = 1000 / 30


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("checkpoint", type=Path, help="a .../pretrained_model folder")
    args = parser.parse_args()

    import torch
    from lerobot.policies.act.modeling_act import ACTPolicy

    policy = ACTPolicy.from_pretrained(str(args.checkpoint)).to("cuda").eval()
    batch = {
        "observation.state": torch.zeros(1, STATE_DIM, device="cuda"),
        "observation.images.cam_left_high": torch.rand(1, *IMAGE_SHAPE, device="cuda"),
    }

    def one_inference() -> float:
        policy.reset()  # forces a fresh forward pass instead of replaying a queued chunk
        torch.cuda.synchronize()
        start = time.perf_counter()
        policy.select_action(batch)
        torch.cuda.synchronize()
        return (time.perf_counter() - start) * 1000

    with torch.no_grad():
        for _ in range(WARMUP_RUNS):
            one_inference()
        timings = [one_inference() for _ in range(TIMED_RUNS)]

    verdict = "fits" if max(timings) < BUDGET_MS else "DOES NOT FIT"
    print(f"chunk_size={policy.config.chunk_size}  parameters={sum(p.numel() for p in policy.parameters()) / 1e6:.1f} M")
    print(f"inference: median {np.median(timings):.1f} ms, max {max(timings):.1f} ms -> {verdict} the {BUDGET_MS:.0f} ms (30 Hz) budget")
    print(f"peak GPU memory: {torch.cuda.max_memory_allocated() / 1e6:.0f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
