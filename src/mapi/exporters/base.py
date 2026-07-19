"""Exporter protocol kept separate from the backend-independent problem model."""

from __future__ import annotations

from abc import ABC, abstractmethod

from ..model import MultiArmPlanningProblem
from ..workspace import ProblemWorkspace


class ProblemExporter(ABC):
    """Write immutable planner input into an already-created workspace."""

    @abstractmethod
    def export(self, problem: MultiArmPlanningProblem, workspace: ProblemWorkspace) -> None:
        """Export a problem or raise ExportError without writing planner output."""
