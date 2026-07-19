from __future__ import annotations

import unittest

from mapi.errors import ProblemValidationError
from mapi.model import JointGoal, MultiArmPlanningProblem

from .support import canonical_task


class ProblemModelTests(unittest.TestCase):
    def test_canonical_problem_round_trips(self) -> None:
        raw = canonical_task("task-a", 2)
        problem = MultiArmPlanningProblem.from_mapping(raw, joint_count=1)

        self.assertEqual(problem.task_id, "task-a")
        self.assertEqual(problem.arm_count, 2)
        self.assertIsInstance(problem.arms[0].goal, JointGoal)
        self.assertEqual(problem.to_mapping(), raw)

    def test_pose_requires_explicit_frame(self) -> None:
        raw = canonical_task("task-a", 1)
        del raw["arms"][0]["base_pose"]["frame_id"]

        with self.assertRaisesRegex(ProblemValidationError, "frame_id"):
            MultiArmPlanningProblem.from_mapping(raw, joint_count=1)

    def test_goal_types_are_strictly_exclusive(self) -> None:
        raw = canonical_task("task-a", 1)
        raw["arms"][0]["goal"]["pose"] = raw["arms"][0]["base_pose"]

        with self.assertRaisesRegex(ProblemValidationError, "unexpected fields"):
            MultiArmPlanningProblem.from_mapping(raw, joint_count=1)

    def test_end_effector_goal_keeps_its_reference_frame(self) -> None:
        raw = canonical_task("task-a", 1)
        raw["arms"][0]["goal"] = {
            "type": "end_effector_pose",
            "pose": {
                "frame_id": "workcell",
                "position": [0, 0, 1],
                "orientation": [0, 0, 0, 1],
            },
        }

        problem = MultiArmPlanningProblem.from_mapping(raw, joint_count=1)

        self.assertEqual(problem.arms[0].goal.pose.frame_id, "workcell")

    def test_legacy_problem_is_converted_without_dataset_task_type(self) -> None:
        raw = {
            "base_poses": [[[-1, 0, 0], [0, 0, 0, 1]]],
            "start_config": [[0]],
            "goal_config": [[1]],
            "target_eff_poses": [[[0, 0, 0], [0, 0, 0, 1]]],
        }

        problem = MultiArmPlanningProblem.from_mapping(
            raw, joint_count=1, fallback_task_id="legacy", legacy_frame_id="world"
        )

        self.assertEqual(problem.task_id, "legacy")
        self.assertIsInstance(problem.arms[0].goal, JointGoal)


if __name__ == "__main__":
    unittest.main()
