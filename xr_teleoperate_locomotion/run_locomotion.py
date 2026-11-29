#!/usr/bin/env python3
"""Resolve this copy's packages without changing installed environments."""
from pathlib import Path
import os
import runpy
import sys

ROOT = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
for path in (ROOT, ROOT / 'teleop/televuer/src', ROOT / 'teleop/teleimager/src'):
    sys.path.insert(0, str(path))
os.chdir(ROOT / 'teleop')
if __name__ == '__main__':
    runpy.run_path(str(ROOT / 'teleop/teleop_hand_and_arm.py'), run_name='__main__')
