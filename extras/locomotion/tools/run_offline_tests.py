#!/usr/bin/env python3
"""Exercise recording and input paths without initializing DDS."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
for directory in (ROOT, ROOT / 'teleop/televuer/src', ROOT / 'teleop/teleimager/src'):
    sys.path.insert(0, str(directory))

if __name__ == '__main__':
    suite = unittest.defaultTestLoader.discover(str(ROOT / 'teleop/tests'), pattern='test_*.py')
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    raise SystemExit(not result.wasSuccessful())
