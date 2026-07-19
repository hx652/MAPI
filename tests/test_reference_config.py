from __future__ import annotations

import json
from pathlib import Path
import re
import unittest

import yaml


REFERENCE = Path(__file__).resolve().parents[1] / "reference_configs" / "ur5"


class UR5ReferenceConfigTests(unittest.TestCase):
    def test_reference_files_are_consistent(self) -> None:
        with (REFERENCE / "model.yaml").open(encoding="utf-8") as stream:
            model = yaml.safe_load(stream)
        with (REFERENCE / "semantic.yaml").open(encoding="utf-8") as stream:
            semantic = yaml.safe_load(stream)
        with (REFERENCE / "joint_limits.yaml").open(encoding="utf-8") as stream:
            limits = yaml.safe_load(stream)
        with (REFERENCE / "kinematics.yaml").open(encoding="utf-8") as stream:
            kinematics = yaml.safe_load(stream)
        with (REFERENCE / "ompl_planning.yaml").open(encoding="utf-8") as stream:
            ompl = yaml.safe_load(stream)
        with (REFERENCE / "planner.json").open(encoding="utf-8") as stream:
            planner = json.load(stream)

        joint_names = semantic["joint_names"]
        self.assertEqual(model["model"], "UR5")
        self.assertEqual(model["variant"], "classic-cb3")
        self.assertEqual(model["kinematic_chain"]["joint_names"], joint_names)
        self.assertEqual(set(limits["joint_limits"]), set(joint_names))
        self.assertEqual(model["export"]["source_group"], "arm")
        self.assertIn("arm", kinematics)
        self.assertIn("arm", ompl)

        planner_id = planner["initial_planning"]["planner_id"]
        self.assertIn(planner_id, ompl["planner_configs"])
        self.assertIn(planner_id, ompl["arm"]["planner_configs"])

    def test_collision_exemptions_are_intra_arm_links(self) -> None:
        with (REFERENCE / "semantic.yaml").open(encoding="utf-8") as stream:
            semantic = yaml.safe_load(stream)

        disabled = semantic["disable_collisions"]
        self.assertTrue(disabled)
        self.assertTrue(all(item["link1"] != item["link2"] for item in disabled))
        instantiated = re.compile(r"^arm_\d+_")
        self.assertTrue(all(not instantiated.match(item["link1"]) for item in disabled))
        self.assertTrue(all(not instantiated.match(item["link2"]) for item in disabled))


if __name__ == "__main__":
    unittest.main()
