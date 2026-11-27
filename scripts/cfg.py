#!/usr/bin/env python3
"""Read a value from configs/task.yaml.  Usage: cfg.py <dotted.key> [--map <ee_map.subkey>]

Examples:
  cfg.py robot.ee                         -> dex3
  cfg.py paths.data_root                  -> /home/<user>/datasets/g1_insulation  (~ expanded)
  cfg.py robot.ee --map ee_map.robot_type -> Unitree_G1_Dex3
Booleans print as true/false so they can be passed straight to LeRobot/tyro flags.
"""
import os
import sys
from pathlib import Path

import yaml

CFG = Path(os.environ.get("G1_TASK_CFG", Path(__file__).resolve().parent.parent / "configs" / "task.yaml"))


def get(d, dotted):
    for k in dotted.split("."):
        if not isinstance(d, dict) or k not in d:
            sys.exit(f"cfg.py: key '{dotted}' not found in {CFG}")
        d = d[k]
    return d


def fmt(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if v is None:
        return ""
    s = str(v)
    return os.path.expanduser(s) if s.startswith("~") else s


def main():
    args = sys.argv[1:]
    if not args:
        sys.exit(__doc__)
    cfg = yaml.safe_load(CFG.read_text())
    val = get(cfg, args[0])
    if len(args) == 3 and args[1] == "--map":
        table = get(cfg, args[2])
        if val not in table:
            sys.exit(f"cfg.py: '{val}' has no entry in {args[2]}")
        val = table[val]
    print(fmt(val))


if __name__ == "__main__":
    main()
