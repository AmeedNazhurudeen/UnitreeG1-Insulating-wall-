"""Toolkit settings, loaded from ``config/settings.env``.

``config/settings.env`` is the single source of truth (the shell scripts source the
same file). An environment variable with the same name always wins over the file.
"""
from __future__ import annotations

import os
import re
from pathlib import Path
from string import Template

TOOLKIT_ROOT = Path(__file__).resolve().parents[1]
_SETTINGS_FILE = TOOLKIT_ROOT / "config" / "settings.env"
_LINE = re.compile(r"^\s*([A-Z0-9_]+)=(.*?)\s*(?:#.*)?$")


def _load(path: Path) -> dict[str, str]:
    """Parse KEY=VALUE lines; ``${NAME}`` expands to earlier keys or the environment."""
    values: dict[str, str] = {"G1_TOOLKIT_ROOT": str(TOOLKIT_ROOT)}
    for raw in path.read_text().splitlines():
        match = _LINE.match(raw)
        if not match:
            continue
        key, value = match.groups()
        value = value.strip('"')
        expanded = Template(value).safe_substitute({**os.environ, **values})
        values[key] = os.environ.get(key, expanded)
    return values


_VALUES = _load(_SETTINGS_FILE)


def _path(key: str) -> Path:
    return Path(_VALUES[key]).resolve()


# Robot network
ROBOT_PC_IP = _VALUES["G1_ROBOT_PC_IP"]
NETWORK_INTERFACE = _VALUES["G1_NETWORK_INTERFACE"]
IMAGE_SERVER_PORT = int(_VALUES["G1_IMAGE_SERVER_PORT"])
QUEST_PORT = int(_VALUES["G1_QUEST_PORT"])

# Robot modes
REGULAR_FSM = int(_VALUES["G1_REGULAR_FSM"])
AUTO_SWITCH_FROM = frozenset(int(x) for x in _VALUES["G1_AUTO_SWITCH_FROM"].split(","))

# Code locations
XR_TELEOP_DIR = _path("G1_XR_TELEOP_DIR")
TELEOP_PYTHON = Path(_VALUES["G1_TELEOP_PYTHON"])

# Recorded data
DATASET_ROOT = _path("G1_DATASET_ROOT")
TASK_NAME = _VALUES["G1_TASK_NAME"]
TASK_DIR = DATASET_ROOT / TASK_NAME

# LeRobot
LEROBOT_WORKDIR = _path("G1_LEROBOT_WORKDIR")
LEROBOT_PYTHON = Path(_VALUES["G1_LEROBOT_PYTHON"])
LEROBOT_REPO = _path("G1_LEROBOT_REPO")
LEROBOT_HOME = _path("G1_LEROBOT_HOME")
LEROBOT_ROBOT_TYPE = _VALUES["G1_LEROBOT_ROBOT_TYPE"]
