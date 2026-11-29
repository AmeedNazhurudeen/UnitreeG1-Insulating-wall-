#!/usr/bin/env python3
"""Stage copies of the labeled-good episodes of some scenarios, ready for conversion.

    select_episodes.py --scenarios S0,S1 --out staging/push/slide_seat_push
    select_episodes.py --scenarios S2   --out staging/pull/slide_seat_pull \\
        --goal "Pull the insulation back to the cavity and fit it"

Only episodes labeled success + keep + train_eligible are used. The recordings themselves
are only read; the output folder must not exist yet. Pure Python, any interpreter works.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from g1kit import episodes, settings  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--scenarios", required=True, help="comma-separated scenario ids, e.g. S0,S1")
    parser.add_argument("--out", required=True, type=Path, help="new folder for the staged copies")
    parser.add_argument("--episodes-dir", type=Path, default=settings.TASK_DIR)
    parser.add_argument("--goal", help="replace the task goal text in the copies")
    parser.add_argument("--desc", help="replace the task description in the copies")
    parser.add_argument("--steps", help="replace the task steps in the copies")
    args = parser.parse_args()

    labels = episodes.read_labels(args.episodes_dir / "labels.csv")
    chosen = episodes.select(labels, set(args.scenarios.split(",")))
    text = {k: v for k, v in (("goal", args.goal), ("desc", args.desc), ("steps", args.steps)) if v}
    staged = episodes.stage(chosen, args.episodes_dir, args.out, text or None)
    print(f"staged {len(staged)} episode(s) into {args.out}: {', '.join(staged)}")
    return 0 if staged else 1


if __name__ == "__main__":
    raise SystemExit(main())
