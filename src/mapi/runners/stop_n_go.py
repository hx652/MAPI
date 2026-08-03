"""Run the MAPI-facing Stop-N-Go executable in one problem workspace."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ..errors import RunnerError
from ..workspace import ProblemWorkspace


_STDOUT_NAME = "stop_n_go.stdout"
_STDERR_NAME = "stop_n_go.stderr"
_EXECUTION_NAME = "stop_n_go.execution.json"
_TERMINATION_GRACE_SECONDS = 5.0


@dataclass(frozen=True)
class StopNGoExecution:
    """Process-level facts from one Stop-N-Go invocation."""

    returncode: int
    timed_out: bool
    duration_seconds: float
    stdout_path: Path
    stderr_path: Path
    execution_path: Path


class StopNGoRunner:
    """Execute ``mapi-stop-and-go`` and preserve its output without interpreting it."""

    def __init__(
        self,
        executable: Path | str = "mapi-stop-and-go",
        *,
        timeout_seconds: float = 300.0,
        export_trajectories: bool = False,
    ):
        self.executable = str(executable)
        self.timeout_seconds = float(timeout_seconds)
        self.export_trajectories = bool(export_trajectories)
        if not self.executable:
            raise RunnerError("Stop-N-Go executable must not be empty")
        if not math.isfinite(self.timeout_seconds) or self.timeout_seconds <= 0.0:
            raise RunnerError("Stop-N-Go timeout must be a positive finite value")

    def run(self, workspace: ProblemWorkspace) -> StopNGoExecution:
        root = workspace.root.resolve()
        if not (root / "manifest.json").is_file():
            raise RunnerError(f"workspace manifest does not exist: {root / 'manifest.json'}")
        if not workspace.output_dir.is_dir():
            raise RunnerError(f"workspace output directory does not exist: {workspace.output_dir}")

        stdout_path = workspace.output_dir / _STDOUT_NAME
        stderr_path = workspace.output_dir / _STDERR_NAME
        execution_path = workspace.output_dir / _EXECUTION_NAME
        pending_paths = {
            stdout_path: workspace.output_dir / f".{_STDOUT_NAME}.tmp",
            stderr_path: workspace.output_dir / f".{_STDERR_NAME}.tmp",
            execution_path: workspace.output_dir / f".{_EXECUTION_NAME}.tmp",
        }
        occupied = [path for path in (*pending_paths, *pending_paths.values()) if path.exists()]
        if occupied:
            raise RunnerError(f"Stop-N-Go output already exists: {occupied[0]}")

        command = [self.executable, "--workspace", str(root)]
        if self.export_trajectories:
            command.append("--export-trajectories")
        process: subprocess.Popen[bytes] | None = None
        started_at = time.monotonic()
        timed_out = False

        try:
            with pending_paths[stdout_path].open("xb") as stdout_stream, pending_paths[
                stderr_path
            ].open("xb") as stderr_stream:
                try:
                    # A separate session lets timeout handling stop the complete process tree.
                    process = subprocess.Popen(
                        command,
                        stdout=stdout_stream,
                        stderr=stderr_stream,
                        start_new_session=True,
                    )
                except OSError as exc:
                    raise RunnerError(f"cannot start Stop-N-Go: {exc}") from exc

                try:
                    process.wait(timeout=self.timeout_seconds)
                except subprocess.TimeoutExpired:
                    timed_out = True
                    self._terminate_process_group(process)

            duration_seconds = time.monotonic() - started_at
            pending_paths[stdout_path].replace(stdout_path)
            pending_paths[stderr_path].replace(stderr_path)

            execution = StopNGoExecution(
                returncode=process.returncode,
                timed_out=timed_out,
                duration_seconds=duration_seconds,
                stdout_path=stdout_path,
                stderr_path=stderr_path,
                execution_path=execution_path,
            )
            metadata = {
                "command": command,
                "returncode": execution.returncode,
                "timed_out": execution.timed_out,
                "duration_seconds": execution.duration_seconds,
            }
            pending_paths[execution_path].write_text(
                json.dumps(metadata, indent=2, sort_keys=True) + "\n",
                encoding="utf-8",
            )
            # Write execution metadata last so its presence marks a completed recording.
            pending_paths[execution_path].replace(execution_path)
            return execution
        except BaseException:
            if process is not None and process.poll() is None:
                self._terminate_process_group(process)
            for pending_path in pending_paths.values():
                try:
                    pending_path.unlink()
                except FileNotFoundError:
                    pass
            raise

    @staticmethod
    def _terminate_process_group(process: subprocess.Popen[bytes]) -> None:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=_TERMINATION_GRACE_SECONDS)
            return
        except subprocess.TimeoutExpired:
            pass

        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()
