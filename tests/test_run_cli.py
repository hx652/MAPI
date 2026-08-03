from __future__ import annotations

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import textwrap
import unittest

import yaml

from mapi.run_cli import main

from .support import create_dataset


class RunCliTests(unittest.TestCase):
    @staticmethod
    def _create_executable(path: Path) -> Path:
        path.write_text(
            "#!/usr/bin/env python3\n"
            + textwrap.dedent(
                """
                import os

                os.write(1, b'{"status":"success"}\\n')
                os.write(2, b'planner log\\n')
                """
            ),
            encoding="utf-8",
        )
        path.chmod(0o755)
        return path

    def test_runs_one_dataset_task_end_to_end(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset", counts=(2,))
            executable = self._create_executable(root / "fake-stop-n-go")

            stdout = io.StringIO()
            with redirect_stdout(stdout):
                returncode = main(
                    [
                        "--dataset-path",
                        str(dataset),
                        "--task-id",
                        "task-0",
                        "--workspace-root",
                        str(root / "workspaces"),
                        "--moveit-config-dir",
                        str(dataset / "robot" / "moveit_config"),
                        "--stop-n-go-executable",
                        str(executable),
                        "--export-trajectories",
                    ]
                )

            workspace = root / "workspaces" / "task-0"
            self.assertEqual(returncode, 0)
            self.assertTrue((workspace / "manifest.json").is_file())
            self.assertEqual(
                (workspace / "output" / "stop_n_go.stdout").read_bytes(),
                b'{"status":"success"}\n',
            )
            self.assertEqual(
                (workspace / "output" / "stop_n_go.stderr").read_bytes(),
                b"planner log\n",
            )
            execution = json.loads(
                (workspace / "output" / "stop_n_go.execution.json").read_text(
                    encoding="utf-8"
                )
            )
            self.assertEqual(execution["returncode"], 0)
            self.assertEqual(execution["command"][-1], "--export-trajectories")
            self.assertIn("stop_n_go.execution.json", stdout.getvalue())

    def test_runs_all_tasks_selected_by_query_arguments(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset", counts=(1, 2, 2, 3))
            executable = self._create_executable(root / "fake-stop-n-go")

            stdout = io.StringIO()
            with redirect_stdout(stdout):
                returncode = main(
                    [
                        "--dataset-path",
                        str(dataset),
                        "--arm-counts",
                        "2",
                        "--num-samples",
                        "2",
                        "--workspace-root",
                        str(root / "workspaces"),
                        "--moveit-config-dir",
                        str(dataset / "robot" / "moveit_config"),
                        "--stop-n-go-executable",
                        str(executable),
                    ]
                )

            self.assertEqual(returncode, 0)
            self.assertEqual(
                {path.name for path in (root / "workspaces").iterdir()},
                {"task-1", "task-2"},
            )
            self.assertEqual(len(stdout.getvalue().splitlines()), 2)

    def test_uses_yaml_selection_with_cli_override(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset", counts=(1, 2, 3))
            executable = self._create_executable(root / "fake-stop-n-go")
            config = root / "run.yaml"
            config.write_text(
                yaml.safe_dump(
                    {
                        "dataset_path": str(dataset),
                        "query": {"task_ids": ["task-0"]},
                    }
                ),
                encoding="utf-8",
            )

            with redirect_stdout(io.StringIO()):
                returncode = main(
                    [
                        "--config",
                        str(config),
                        "--task-id",
                        "task-2",
                        "--workspace-root",
                        str(root / "workspaces"),
                        "--moveit-config-dir",
                        str(dataset / "robot" / "moveit_config"),
                        "--stop-n-go-executable",
                        str(executable),
                    ]
                )

            self.assertEqual(returncode, 0)
            self.assertFalse((root / "workspaces" / "task-0").exists())
            self.assertTrue((root / "workspaces" / "task-2").is_dir())


if __name__ == "__main__":
    unittest.main()
