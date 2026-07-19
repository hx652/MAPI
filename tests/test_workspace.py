from __future__ import annotations

from pathlib import Path
import tempfile
import unittest

from mapi.errors import ExportError
from mapi.workspace import ProblemWorkspace


class ProblemWorkspaceTests(unittest.TestCase):
    def test_existing_workspace_is_never_deleted(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            parent = Path(directory)
            existing = parent / "task-a"
            (existing / "output").mkdir(parents=True)
            marker = existing / "output" / "result.json"
            marker.write_text("important result", encoding="utf-8")

            with self.assertRaises(ExportError):
                ProblemWorkspace.create(parent, "task-a")

            self.assertEqual(marker.read_text(encoding="utf-8"), "important result")


if __name__ == "__main__":
    unittest.main()
