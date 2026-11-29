"""Episode selection and staging: right episodes chosen, originals never touched."""
import csv
import json
import tempfile
import unittest
from pathlib import Path

from g1kit import episodes

HEADER = ["episode", "keep", "outcome", "scenario_id", "train_eligible"]
ROWS = [
    ("episode_0001", "false", "failure", "S1", "false"),
    ("episode_0003", "false", "failure", "S0", "false"),
    ("episode_0004", "true", "success", "S1", "true"),
    ("episode_0005", "true", "success", "S1", "true"),
    ("episode_0006", "false", "failure", "S1", "false"),
    ("episode_0007", "true", "success", "S1", "false"),   # success but not train-eligible
    ("episode_0013", "true", "success", "S2", "true"),
]


def write_dataset(root: Path) -> None:
    with (root / "labels.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(HEADER)
        writer.writerows(ROWS)
    for name, *_ in ROWS:
        (root / name).mkdir()
        (root / name / "data.json").write_text(json.dumps({"text": {"goal": "old"}, "data": []}))
    (root / "episode_0005" / "data.json").write_text('{"text": {"goal": "old"}, "da')  # truncated


class SelectionTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)
        write_dataset(self.root)
        self.labels = episodes.read_labels(self.root / "labels.csv")

    def tearDown(self):
        self._tmp.cleanup()

    def names(self, scenarios):
        return [label.episode for label in episodes.select(self.labels, scenarios)]

    def test_only_successful_kept_train_eligible_episodes(self):
        self.assertEqual(self.names({"S0", "S1"}), ["episode_0004", "episode_0005"])

    def test_other_scenario(self):
        self.assertEqual(self.names({"S2"}), ["episode_0013"])

    def test_unknown_scenario_selects_nothing(self):
        self.assertEqual(self.names({"S9"}), [])

    def test_staging_copies_skips_corrupt_and_leaves_originals_alone(self):
        before = (self.root / "episode_0004" / "data.json").read_text()
        chosen = episodes.select(self.labels, {"S1"})
        out = self.root / "staged"
        staged = episodes.stage(chosen, self.root, out, {"goal": "new goal"})
        self.assertEqual(staged, ["episode_0004"])                     # 0005 is truncated -> skipped
        self.assertEqual(json.loads((out / "episode_0004" / "data.json").read_text())["text"]["goal"], "new goal")
        self.assertEqual((self.root / "episode_0004" / "data.json").read_text(), before)

    def test_staging_refuses_an_existing_folder(self):
        (self.root / "staged").mkdir()
        with self.assertRaises(FileExistsError):
            episodes.stage([], self.root, self.root / "staged")


if __name__ == "__main__":
    unittest.main()
