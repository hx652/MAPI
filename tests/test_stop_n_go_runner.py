from __future__ import annotations

import json
from pathlib import Path
import tempfile
import textwrap
import unittest

from mapi.errors import RunnerError
from mapi.runners import StopNGoRunner
from mapi.workspace import ProblemWorkspace


class StopNGoRunnerTests(unittest.TestCase):
    def _workspace(self, root: Path) -> ProblemWorkspace:
        workspace = ProblemWorkspace.create(root, "task-a")
        (workspace.root / "manifest.json").write_text("{}\n", encoding="utf-8")
        return workspace

    def _executable(self, root: Path, body: str) -> Path:
        executable = root / "fake-stop-n-go"
        executable.write_text(
            "#!/usr/bin/env python3\n" + textwrap.dedent(body),
            encoding="utf-8",
        )
        executable.chmod(0o755)
        return executable

    def test_records_raw_output_and_nonzero_exit(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            workspace = self._workspace(root)
            executable = self._executable(
                root,
                """
                import os
                import sys

                os.write(1, b'{"status":"stop_n_go_failure"}\\n')
                os.write(2, b'planner diagnostic\\n')
                sys.exit(7)
                """,
            )

            execution = StopNGoRunner(executable, timeout_seconds=2.0).run(workspace)

            self.assertEqual(execution.returncode, 7)
            self.assertFalse(execution.timed_out)
            self.assertEqual(
                execution.stdout_path.read_bytes(),
                b'{"status":"stop_n_go_failure"}\n',
            )
            self.assertEqual(execution.stderr_path.read_bytes(), b"planner diagnostic\n")
            metadata = json.loads(execution.execution_path.read_text(encoding="utf-8"))
            self.assertEqual(metadata["returncode"], 7)
            self.assertFalse(metadata["timed_out"])
            self.assertEqual(
                metadata["command"],
                [str(executable), "--workspace", str(workspace.root.resolve())],
            )

    def test_timeout_preserves_partial_output(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            workspace = self._workspace(root)
            executable = self._executable(
                root,
                """
                import os
                import time

                os.write(1, b'partial stdout')
                os.write(2, b'partial stderr')
                time.sleep(30)
                """,
            )

            execution = StopNGoRunner(executable, timeout_seconds=0.1).run(workspace)

            self.assertTrue(execution.timed_out)
            self.assertLess(execution.returncode, 0)
            self.assertEqual(execution.stdout_path.read_bytes(), b"partial stdout")
            self.assertEqual(execution.stderr_path.read_bytes(), b"partial stderr")

    def test_export_trajectories_adds_planner_flag(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            workspace = self._workspace(root)
            executable = self._executable(root, "pass\n")

            execution = StopNGoRunner(
                executable,
                timeout_seconds=2.0,
                export_trajectories=True,
            ).run(workspace)

            metadata = json.loads(execution.execution_path.read_text(encoding="utf-8"))
            self.assertEqual(
                metadata["command"],
                [
                    str(executable),
                    "--workspace",
                    str(workspace.root.resolve()),
                    "--export-trajectories",
                ],
            )

    def test_existing_output_is_not_overwritten(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            workspace = self._workspace(root)
            existing = workspace.output_dir / "stop_n_go.stdout"
            existing.write_bytes(b"keep me")

            with self.assertRaises(RunnerError):
                StopNGoRunner("/unused/executable").run(workspace)

            self.assertEqual(existing.read_bytes(), b"keep me")


if __name__ == "__main__":
    unittest.main()
