"""Command-line entry point for the Stop-N-Go runner."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Sequence

from ..errors import RunnerError
from ..workspace import ProblemWorkspace
from .stop_n_go import StopNGoRunner


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run Stop-N-Go in a MAPI workspace")
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--executable", default="mapi-stop-and-go")
    parser.add_argument("--timeout-seconds", type=float, default=300.0)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_argument_parser().parse_args(argv)
    try:
        execution = StopNGoRunner(
            args.executable,
            timeout_seconds=args.timeout_seconds,
        ).run(ProblemWorkspace(args.workspace))
    except RunnerError as exc:
        print(f"Stop-N-Go runner error: {exc}", file=sys.stderr)
        return 2

    if execution.timed_out:
        return 124
    return 0 if execution.returncode == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
