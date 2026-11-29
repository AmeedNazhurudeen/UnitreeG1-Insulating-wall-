"""Checksum manifest detects any change; settings.env is read consistently."""
import importlib.util
import tempfile
import unittest
from pathlib import Path

from g1kit import settings

spec = importlib.util.spec_from_file_location("checksums", settings.TOOLKIT_ROOT / "tools" / "checksums.py")
checksums = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checksums)


class ChecksumTest(unittest.TestCase):
    def test_verify_passes_then_detects_change_and_deletion(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder, manifest = Path(tmp) / "data", Path(tmp) / "m.sha256"
            (folder / "sub").mkdir(parents=True)
            (folder / "a.txt").write_text("one")
            (folder / "sub" / "b.txt").write_text("two")
            checksums.make(folder, manifest)
            self.assertEqual(checksums.verify(folder, manifest), 0)
            (folder / "a.txt").write_text("changed")
            self.assertEqual(checksums.verify(folder, manifest), 1)
            (folder / "a.txt").write_text("one")
            (folder / "sub" / "b.txt").unlink()
            self.assertEqual(checksums.verify(folder, manifest), 1)


class SettingsTest(unittest.TestCase):
    def test_values_are_loaded_and_expanded(self):
        self.assertEqual(settings.REGULAR_FSM, 501)
        self.assertEqual(settings.AUTO_SWITCH_FROM, frozenset({802}))
        self.assertTrue(str(settings.TASK_DIR).endswith(f"insulation_real_v1/{settings.TASK_NAME}"))
        self.assertNotIn("${", str(settings.XR_TELEOP_DIR))


if __name__ == "__main__":
    unittest.main()
