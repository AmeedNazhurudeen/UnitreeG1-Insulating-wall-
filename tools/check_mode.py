#!/usr/bin/env python3
"""Check that the G1 is in Regular mode (FSM 501) before teleop.

    check_mode.py          read-only: print the mode, exit 1 unless it is 501
    check_mode.py --fix    also switch Running (802) -> Regular (501); every other mode is refused

Run with the teleop Python (conda env `tv`).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from g1kit import robot_mode, settings  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--fix", action="store_true", help="switch 802 -> 501 if needed")
    args = parser.parse_args()

    try:
        client = robot_mode.connect()
    except Exception as error:  # the SDK raises a bare Exception when the interface has no link
        print(f"NOT READY: cannot reach the robot on {settings.NETWORK_INTERFACE} ({error}). Is the LAN cable plugged in?")
        return 2
    try:
        before = robot_mode.read_fsm(client)
        mode = robot_mode.ensure_regular_mode(client, allow_switch=args.fix)
    except robot_mode.ModeError as error:
        print(f"NOT READY: {error}")
        return 1
    note = "already" if before == mode else f"switched from {before} to"
    print(f"OK: robot {note} Regular mode ({settings.REGULAR_FSM})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
