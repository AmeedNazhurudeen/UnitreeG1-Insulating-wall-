#!/usr/bin/env python3
"""Control a running teleop from the terminal (the teleop must be started with --ipc).

    teleop_ctl.py status    show the heartbeat (START / READY / RECORD_RUNNING)
    teleop_ctl.py start     robot arms and hands begin following the Quest controllers
    teleop_ctl.py record    start a recording; run again to save it
    teleop_ctl.py stop      save any running recording, then shut the teleop down cleanly

Run with the teleop Python (conda env `tv`).
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from g1kit.teleop_control import TeleopController, TeleopOffline  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("action", choices=["status", "start", "record", "stop"])
    action = parser.parse_args().action

    try:
        teleop = TeleopController()
        if action == "start":
            teleop.start_tracking()
        elif action == "record":
            was_recording = teleop.status()["RECORD_RUNNING"]
            teleop.toggle_recording()
            print("saving episode..." if was_recording else "recording started")
        elif action == "stop":
            teleop.stop()
        time.sleep(1.0)  # let the heartbeat reflect the command
        print(teleop.status() if action != "stop" else "stop sent")
        teleop.close()
    except TeleopOffline as error:
        print(f"offline: {error}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
