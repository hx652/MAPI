from __future__ import annotations

from pathlib import Path
import hashlib
import sqlite3
import tempfile
import unittest

from mapi.config import DatasetQuery
from mapi.dataset import MultiArmPlanningDataset
from mapi.errors import DatasetError

from .support import create_dataset


class DatasetTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.root = create_dataset(Path(self.temporary.name))
        # An unindexed invalid task proves construction does not scan tasks/.
        (self.root / "tasks" / "broken.json").write_text("not json", encoding="utf-8")
        self.dataset = MultiArmPlanningDataset(self.root)

    def tearDown(self) -> None:
        self.temporary.cleanup()

    def test_summary_and_lazy_load(self) -> None:
        self.assertEqual(self.dataset.summary(), {1: 1, 2: 2, 3: 1})
        entries = self.dataset.select(DatasetQuery(arm_counts=(2,)))

        self.assertEqual([entry.task_id for entry in entries], ["task-1", "task-2"])
        self.assertEqual(self.dataset.load_problem(entries[0]).arm_count, 2)

    def test_seeded_sampling_is_reproducible(self) -> None:
        query = DatasetQuery(num_samples=2, shuffle=True, seed=42)
        first = self.dataset.select(query)
        second = self.dataset.select(query)

        self.assertEqual(first, second)
        self.assertEqual(len(first), 2)

    def test_per_arm_limits(self) -> None:
        query = DatasetQuery(samples_per_arm_count=((1, 1), (2, 1)), shuffle=True, seed=4)
        selected = self.dataset.select(query)

        self.assertEqual([entry.arm_count for entry in selected], [1, 2])

    def test_explicit_ids_preserve_requested_order(self) -> None:
        query = DatasetQuery(task_ids=("task-3", "task-0"))
        selected = self.dataset.select(query)

        self.assertEqual([entry.task_id for entry in selected], ["task-3", "task-0"])

    def test_unknown_explicit_id_fails(self) -> None:
        with self.assertRaises(DatasetError):
            self.dataset.select(DatasetQuery(task_ids=("unknown",)))

    def test_changed_task_is_rejected_as_stale(self) -> None:
        path = self.root / "tasks" / "task-0.json"
        raw = path.read_text(encoding="utf-8").replace('"positions": [1.0]', '"positions": [2.0]')
        path.write_text(raw, encoding="utf-8")

        with self.assertRaisesRegex(DatasetError, "checksum differs"):
            self.dataset.load_problem("task-0")

    def test_task_id_must_match_index(self) -> None:
        path = self.root / "tasks" / "task-0.json"
        raw = path.read_text(encoding="utf-8").replace('"task-0"', '"different"', 1)
        path.write_text(raw, encoding="utf-8")
        encoded = path.read_bytes()
        stat = path.stat()
        connection = sqlite3.connect(self.root / "index.sqlite")
        connection.execute(
            "UPDATE tasks SET file_size=?, mtime_ns=?, content_sha256=? WHERE task_id=?",
            (stat.st_size, stat.st_mtime_ns, hashlib.sha256(encoded).hexdigest(), "task-0"),
        )
        connection.commit()
        connection.close()

        with self.assertRaisesRegex(DatasetError, "task ID differs"):
            self.dataset.load_problem("task-0")


if __name__ == "__main__":
    unittest.main()
