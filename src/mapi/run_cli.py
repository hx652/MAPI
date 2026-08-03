"""Run selected dataset tasks through export and Stop-N-Go."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Sequence

from .config import add_run_config_arguments, run_config_from_namespace
from .dataset import MultiArmPlanningDataset
from .errors import MapiError
from .exporters import MoveItProblemExporter
from .runners import StopNGoRunner
from .workspace import ProblemWorkspace


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run MAPI tasks with Stop-N-Go")
    add_run_config_arguments(parser)
    parser.add_argument("--workspace-root", type=Path, required=True)
    parser.add_argument("--moveit-config-dir", type=Path, required=True)
    parser.add_argument("--stop-n-go-executable", default="mapi-stop-and-go")
    parser.add_argument("--timeout-seconds", type=float, default=300.0)
    parser.add_argument(
        "--export-trajectories",
        action="store_true",
        help="ask mapi-stop-and-go to write output/trajectories.json",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_argument_parser().parse_args(argv)

    try:
        config = run_config_from_namespace(args)
        dataset = MultiArmPlanningDataset(config.dataset_path)
        robot = dataset.manifest.robot
        exporter = MoveItProblemExporter(
            robot.urdf_path,
            robot.semantic_path,
            config_dir=args.moveit_config_dir,
            model_version=robot.model_version,
            resource_digest=robot.resource_digest,
            world_frame=robot.world_frame,
        )
        runner = StopNGoRunner(
            args.stop_n_go_executable,
            timeout_seconds=args.timeout_seconds,
            export_trajectories=args.export_trajectories,
        )

        exit_code = 0
        for entry in dataset.iter_selected(config.query):
            problem = dataset.load_problem(entry)
            workspace = ProblemWorkspace.create(args.workspace_root, problem.task_id)
            exporter.export(problem, workspace)

            # The workspace remains the complete record even when the planner fails.
            execution = runner.run(workspace)
            print(execution.execution_path)
            if execution.timed_out:
                exit_code = 124
            elif execution.returncode != 0 and exit_code == 0:
                exit_code = 1
    except MapiError as exc:
        print(f"MAPI run error: {exc}", file=sys.stderr)
        return 2

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
