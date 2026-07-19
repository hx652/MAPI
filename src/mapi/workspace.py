"""Filesystem boundary shared by problem exporters and planner subprocesses."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re
import shutil

from .errors import ExportError


_SAFE_NAME = re.compile(r"^[A-Za-z0-9_.-]+$")


@dataclass(frozen=True)
class ProblemWorkspace:
    """Own the directory layout without owning backend-specific file content."""

    root: Path

    @classmethod
    def create(cls, parent: Path | str, task_id: str) -> "ProblemWorkspace":
        if not _SAFE_NAME.fullmatch(task_id):
            raise ExportError("task_id contains characters unsafe for a workspace name")
        root = Path(parent).resolve() / task_id
        created = False
        try:
            root.mkdir(parents=True, exist_ok=False)
            created = True
            (root / "input" / "moveit").mkdir(parents=True)
            (root / "output").mkdir()
        except OSError as exc:
            if created and root.exists():
                shutil.rmtree(root)
            raise ExportError(f"cannot create workspace {root}: {exc}") from exc
        return cls(root)

    @property
    def input_dir(self) -> Path:
        return self.root / "input"

    @property
    def moveit_dir(self) -> Path:
        return self.input_dir / "moveit"

    @property
    def output_dir(self) -> Path:
        return self.root / "output"
