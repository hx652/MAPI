"""Backend-independent domain objects for one multi-arm planning problem."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping, Sequence, Union, cast

from .errors import ProblemValidationError

PROBLEM_SCHEMA_VERSION = "1.0"


def _finite_tuple(value: Any, size: int, field: str) -> tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ProblemValidationError(f"{field} must contain {size} numbers")
    if any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in value):
        raise ProblemValidationError(f"{field} must contain only numbers")
    result = tuple(float(item) for item in value)
    if not all(math.isfinite(item) for item in result):
        raise ProblemValidationError(f"{field} must contain only finite numbers")
    return result


@dataclass(frozen=True)
class Pose:
    """A rigid transform whose reference frame is always explicit."""

    frame_id: str
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]

    def __post_init__(self) -> None:
        if not self.frame_id:
            raise ProblemValidationError("pose.frame_id must not be empty")
        if len(self.position) != 3 or len(self.orientation) != 4:
            raise ProblemValidationError("pose has invalid dimensions")
        if not all(math.isfinite(value) for value in (*self.position, *self.orientation)):
            raise ProblemValidationError("pose must contain only finite numbers")
        norm = math.sqrt(sum(value * value for value in self.orientation))
        if not 0.999 <= norm <= 1.001:
            raise ProblemValidationError("pose orientation must be a unit quaternion")

    @classmethod
    def from_mapping(cls, data: Any) -> "Pose":
        if not isinstance(data, Mapping):
            raise ProblemValidationError("pose must be an object")
        return cls(
            frame_id=str(data.get("frame_id", "")),
            position=cast(
                tuple[float, float, float],
                _finite_tuple(data.get("position"), 3, "pose.position"),
            ),
            orientation=cast(
                tuple[float, float, float, float],
                _finite_tuple(data.get("orientation"), 4, "pose.orientation"),
            ),
        )

    @classmethod
    def from_legacy(cls, data: Any, frame_id: str) -> "Pose":
        if not isinstance(data, (list, tuple)) or len(data) != 2:
            raise ProblemValidationError("legacy pose must be [position, orientation]")
        return cls(
            frame_id=frame_id,
            position=cast(
                tuple[float, float, float],
                _finite_tuple(data[0], 3, "pose.position"),
            ),
            orientation=cast(
                tuple[float, float, float, float],
                _finite_tuple(data[1], 4, "pose.orientation"),
            ),
        )

    def to_mapping(self) -> dict[str, Any]:
        return {
            "frame_id": self.frame_id,
            "position": list(self.position),
            "orientation": list(self.orientation),
        }


@dataclass(frozen=True)
class JointGoal:
    """A goal expressed in the model's declared joint order."""

    positions: tuple[float, ...]
    type: str = "joint"

    def __post_init__(self) -> None:
        if not self.positions or not all(math.isfinite(value) for value in self.positions):
            raise ProblemValidationError("joint goal must contain finite positions")


@dataclass(frozen=True)
class EndEffectorPoseGoal:
    """A goal expressed as an end-effector pose."""

    pose: Pose
    type: str = "end_effector_pose"


PlanningGoal = Union[JointGoal, EndEffectorPoseGoal]


def _parse_goal(data: Any, joint_count: int) -> PlanningGoal:
    if not isinstance(data, Mapping):
        raise ProblemValidationError("arm.goal must be an object")
    goal_type = data.get("type")
    if goal_type == "joint":
        unexpected = set(data) - {"type", "positions"}
        if unexpected:
            raise ProblemValidationError(f"joint goal has unexpected fields: {sorted(unexpected)}")
        return JointGoal(_finite_tuple(data.get("positions"), joint_count, "goal.positions"))
    if goal_type == "end_effector_pose":
        unexpected = set(data) - {"type", "pose"}
        if unexpected:
            raise ProblemValidationError(
                f"end-effector goal has unexpected fields: {sorted(unexpected)}"
            )
        return EndEffectorPoseGoal(Pose.from_mapping(data.get("pose")))
    raise ProblemValidationError("goal.type must be 'joint' or 'end_effector_pose'")


@dataclass(frozen=True)
class ArmPlanningProblem:
    """Instance-specific state for one arm in a homogeneous setup."""

    base_pose: Pose
    start_state: tuple[float, ...]
    goal: PlanningGoal

    def __post_init__(self) -> None:
        if not self.start_state or not all(math.isfinite(value) for value in self.start_state):
            raise ProblemValidationError("start_state must contain finite positions")
        if isinstance(self.goal, JointGoal) and len(self.start_state) != len(self.goal.positions):
            raise ProblemValidationError("joint goal dimension must match start_state")

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any], joint_count: int) -> "ArmPlanningProblem":
        if not isinstance(data, Mapping):
            raise ProblemValidationError("each arm must be an object")
        return cls(
            base_pose=Pose.from_mapping(data.get("base_pose")),
            start_state=_finite_tuple(data.get("start_state"), joint_count, "start_state"),
            goal=_parse_goal(data.get("goal"), joint_count),
        )


@dataclass(frozen=True)
class MultiArmPlanningProblem:
    """A validated, backend-independent planning problem."""

    task_id: str
    arms: tuple[ArmPlanningProblem, ...]

    def __post_init__(self) -> None:
        if not self.task_id:
            raise ProblemValidationError("task_id must not be empty")
        if not self.arms:
            raise ProblemValidationError("a problem must contain at least one arm")
        joint_counts = {len(arm.start_state) for arm in self.arms}
        if len(joint_counts) != 1:
            raise ProblemValidationError("all homogeneous arms must use the same joint dimension")

    @property
    def arm_count(self) -> int:
        return len(self.arms)

    @classmethod
    def from_mapping(
        cls,
        data: Mapping[str, Any],
        *,
        joint_count: int,
        fallback_task_id: str | None = None,
        legacy_frame_id: str | None = None,
    ) -> "MultiArmPlanningProblem":
        if not isinstance(data, Mapping):
            raise ProblemValidationError("problem must be an object")
        if "arms" in data:
            if data.get("schema_version") != PROBLEM_SCHEMA_VERSION:
                raise ProblemValidationError(
                    f"canonical problem schema_version must be {PROBLEM_SCHEMA_VERSION!r}"
                )
            task_id = str(data.get("task_id") or fallback_task_id or "")
            arms_data = data["arms"]
            if not isinstance(arms_data, list):
                raise ProblemValidationError("arms must be an array")
            arms = tuple(ArmPlanningProblem.from_mapping(arm, joint_count) for arm in arms_data)
            return cls(task_id=task_id, arms=arms)
        if legacy_frame_id is None:
            raise ProblemValidationError("canonical problem must contain arms")
        return cls._from_legacy(
            data,
            joint_count=joint_count,
            task_id=str(data.get("task_id") or fallback_task_id or ""),
            frame_id=legacy_frame_id,
        )

    @classmethod
    def _from_legacy(
        cls,
        data: Mapping[str, Any],
        *,
        joint_count: int,
        task_id: str,
        frame_id: str,
    ) -> "MultiArmPlanningProblem":
        """Convert the previous parallel-array format, preferring its joint goal."""
        required = ("base_poses", "start_config", "goal_config")
        if any(field not in data for field in required):
            raise ProblemValidationError(f"legacy problem requires {required}")
        base_poses = data["base_poses"]
        starts = data["start_config"]
        goals = data["goal_config"]
        if not all(isinstance(value, list) for value in (base_poses, starts, goals)):
            raise ProblemValidationError("legacy arm fields must be arrays")
        if not len(base_poses) == len(starts) == len(goals):
            raise ProblemValidationError("legacy arm arrays must have equal lengths")
        arms = tuple(
            ArmPlanningProblem(
                base_pose=Pose.from_legacy(base_pose, frame_id),
                start_state=_finite_tuple(start, joint_count, "start_config"),
                goal=JointGoal(_finite_tuple(goal, joint_count, "goal_config")),
            )
            for base_pose, start, goal in zip(base_poses, starts, goals)
        )
        return cls(task_id=task_id, arms=arms)

    def to_mapping(self) -> dict[str, Any]:
        arms: list[dict[str, Any]] = []
        for arm in self.arms:
            if isinstance(arm.goal, JointGoal):
                goal: dict[str, Any] = {
                    "type": arm.goal.type,
                    "positions": list(arm.goal.positions),
                }
            else:
                goal = {"type": arm.goal.type, "pose": arm.goal.pose.to_mapping()}
            arms.append(
                {
                    "base_pose": arm.base_pose.to_mapping(),
                    "start_state": list(arm.start_state),
                    "goal": goal,
                }
            )
        return {"schema_version": PROBLEM_SCHEMA_VERSION, "task_id": self.task_id, "arms": arms}
