"""Choose which recorded episodes go into a dataset, and stage copies of them.

Selection uses the labels written by the episode labeler (``labels.csv``): an episode is
used only if it is labeled ``success``, ``keep=true`` and ``train_eligible=true`` and its
scenario is one of the requested ones. Originals are never modified: staging makes copies.
"""
from __future__ import annotations

import csv
import json
import shutil
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Label:
    episode: str
    scenario_id: str
    outcome: str
    keep: bool
    train_eligible: bool


def read_labels(labels_csv: Path) -> list[Label]:
    with labels_csv.open(newline="") as handle:
        return [
            Label(
                episode=row["episode"],
                scenario_id=row["scenario_id"],
                outcome=row["outcome"],
                keep=row["keep"].strip().lower() == "true",
                train_eligible=row["train_eligible"].strip().lower() == "true",
            )
            for row in csv.DictReader(handle)
        ]


def select(labels: list[Label], scenarios: set[str]) -> list[Label]:
    """Labeled-successful, kept, train-eligible episodes of the given scenarios, in order."""
    chosen = [
        label for label in labels
        if label.scenario_id in scenarios
        and label.outcome == "success" and label.keep and label.train_eligible
    ]
    return sorted(chosen, key=lambda label: label.episode)


def is_readable(episode_dir: Path) -> bool:
    """True if the episode's data.json parses (an episode killed mid-write is truncated)."""
    try:
        json.loads((episode_dir / "data.json").read_text())
    except (OSError, ValueError):
        return False
    return True


def stage(
    chosen: list[Label],
    episodes_dir: Path,
    out_dir: Path,
    task_text: dict[str, str] | None = None,
) -> list[str]:
    """Copy the chosen episodes into ``out_dir`` (must not exist). Returns staged names.

    ``task_text`` (goal / desc / steps) replaces the text in the COPIES only.
    """
    if out_dir.exists():
        raise FileExistsError(f"{out_dir} already exists; refusing to overwrite")
    staged: list[str] = []
    for label in chosen:
        source = episodes_dir / label.episode
        if not is_readable(source):
            print(f"skip {label.episode}: data.json is unreadable")
            continue
        shutil.copytree(source, out_dir / label.episode)
        staged.append(label.episode)
    if task_text:
        for name in staged:
            _rewrite_task_text(out_dir / name / "data.json", task_text)
    return staged


def _rewrite_task_text(data_json: Path, task_text: dict[str, str]) -> None:
    data = json.loads(data_json.read_text())
    data["text"].update(task_text)
    data_json.write_text(json.dumps(data))
