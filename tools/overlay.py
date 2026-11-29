#!/usr/bin/env python3
"""Keep Unitree's xr_teleoperate in sync with our changes (teleop_overlay/).

    overlay.py status    list each overlay file: identical / DIFFERENT / missing in xr_teleoperate
    overlay.py apply     copy the overlay files into xr_teleoperate (overwrites; makes no backups)

teleop_overlay/ mirrors xr_teleoperate's folder layout, so a file is replaced by the file at
the same relative path. Pure Python, any interpreter works.
"""
from __future__ import annotations

import argparse
import filecmp
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from g1kit import settings  # noqa: E402

OVERLAY = settings.TOOLKIT_ROOT / "teleop_overlay"
IGNORED = {"README.md"}


def overlay_files() -> list[Path]:
    return sorted(p.relative_to(OVERLAY) for p in OVERLAY.rglob("*")
                  if p.is_file() and p.name not in IGNORED and "__pycache__" not in p.parts)


def state(relative: Path) -> str:
    target = settings.XR_TELEOP_DIR / relative
    if not target.exists():
        return "missing"
    return "identical" if filecmp.cmp(OVERLAY / relative, target, shallow=False) else "DIFFERENT"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("action", choices=["status", "apply"])
    action = parser.parse_args().action

    for relative in overlay_files():
        before = state(relative)
        if action == "apply" and before != "identical":
            target = settings.XR_TELEOP_DIR / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(OVERLAY / relative, target)
            before = f"{before} -> copied"
        print(f"{before:<20} {relative}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
