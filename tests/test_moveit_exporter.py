from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

from mapi.errors import ExportError
from mapi.exporters import MoveItProblemExporter
from mapi.model import MultiArmPlanningProblem
from mapi.workspace import ProblemWorkspace

from .support import canonical_task, create_dataset, create_moveit_config


class MoveItExporterTests(unittest.TestCase):
    def test_export_generates_namespaced_fixed_base_model(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset")
            workspace = ProblemWorkspace.create(root / "work", "task-a")
            problem = MultiArmPlanningProblem.from_mapping(
                canonical_task("task-a", 2), joint_count=1
            )
            exporter = MoveItProblemExporter(
                dataset / "robot" / "robot.urdf",
                dataset / "robot" / "semantic.yaml",
                config_dir=dataset / "robot" / "moveit_config",
                model_version="test-v1",
                resource_digest="sha256:test-resource-closure",
            )

            exporter.export(problem, workspace)

            urdf = ET.parse(workspace.moveit_dir / "robot.urdf").getroot()
            link_names = {link.get("name") for link in urdf.findall("link")}
            joint_names = {joint.get("name") for joint in urdf.findall("joint")}
            self.assertIn("world", link_names)
            self.assertIn("arm_0_base_link", link_names)
            self.assertIn("arm_1_joint_1", joint_names)
            self.assertNotIn("arm_0_world", link_names)
            self.assertEqual(len(urdf.findall("joint[@name='arm_0_mount_joint']")), 1)
            arm_1_origin = urdf.find("joint[@name='arm_1_mount_joint']/origin")
            self.assertEqual(arm_1_origin.get("xyz"), "1 0 0")
            mesh = urdf.find(".//mesh")
            self.assertEqual(mesh.get("filename"), "resources/meshes/link.stl")
            self.assertTrue((workspace.moveit_dir / "resources").is_symlink())

            srdf = ET.parse(workspace.moveit_dir / "robot.srdf").getroot()
            disabled = srdf.findall("disable_collisions")
            self.assertEqual(len(disabled), 2)
            self.assertTrue(
                all(
                    item.get("link1").split("_")[1]
                    == item.get("link2").split("_")[1]
                    for item in disabled
                )
            )
            mapping = json.loads((workspace.moveit_dir / "mapping.json").read_text())
            self.assertEqual(mapping["arms"][1]["joint_names"], ["arm_1_joint_1"])

            self.assertEqual(
                {path.name for path in workspace.input_dir.iterdir()},
                {"problem.json", "planner.json", "moveit"},
            )
            self.assertEqual(
                {path.name for path in workspace.moveit_dir.iterdir()},
                {
                    "robot.urdf",
                    "robot.srdf",
                    "mapping.json",
                    "joint_limits.yaml",
                    "kinematics.yaml",
                    "ompl_planning.yaml",
                    "resources",
                },
            )
            planner = json.loads((workspace.input_dir / "planner.json").read_text())
            self.assertEqual(planner["random_seed"], 7)
            joint_limits = yaml.safe_load(
                (workspace.moveit_dir / "joint_limits.yaml").read_text()
            )
            self.assertEqual(
                set(joint_limits["joint_limits"]),
                {"arm_0_joint_1", "arm_1_joint_1"},
            )
            kinematics = yaml.safe_load(
                (workspace.moveit_dir / "kinematics.yaml").read_text()
            )
            self.assertEqual(set(kinematics), {"arm_0", "arm_1"})
            ompl = yaml.safe_load(
                (workspace.moveit_dir / "ompl_planning.yaml").read_text()
            )
            self.assertNotIn("arm", ompl)
            self.assertEqual(ompl["arm_0"], ompl["arm_1"])

            manifest = json.loads((workspace.root / "manifest.json").read_text())
            self.assertEqual(manifest["protocol_version"], "1.0")
            self.assertEqual(manifest["resource_digest"], "sha256:test-resource-closure")
            self.assertEqual(
                set(manifest["input"]),
                {
                    "problem",
                    "planner",
                    "urdf",
                    "srdf",
                    "mapping",
                    "joint_limits",
                    "kinematics",
                    "planning_pipeline",
                    "resources",
                },
            )
            self.assertTrue(
                all(
                    (workspace.root / relative).exists()
                    for relative in manifest["input"].values()
                )
            )
            self.assertEqual(list(workspace.output_dir.iterdir()), [])

    def test_unknown_end_effector_frame_is_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset")
            workspace = ProblemWorkspace.create(root / "work", "task-a")
            raw = canonical_task("task-a", 1)
            raw["arms"][0]["goal"] = {
                "type": "end_effector_pose",
                "pose": {
                    "frame_id": "unmodeled_workcell",
                    "position": [0, 0, 1],
                    "orientation": [0, 0, 0, 1],
                },
            }
            problem = MultiArmPlanningProblem.from_mapping(raw, joint_count=1)
            exporter = MoveItProblemExporter(
                dataset / "robot" / "robot.urdf",
                dataset / "robot" / "semantic.yaml",
                config_dir=dataset / "robot" / "moveit_config",
                model_version="test-v1",
                resource_digest="sha256:test-resource-closure",
            )

            with self.assertRaisesRegex(ExportError, "world frame"):
                exporter.export(problem, workspace)

            self.assertEqual(list(workspace.moveit_dir.iterdir()), [])

    def test_failed_export_restores_empty_input_and_can_be_retried(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset")
            workspace = ProblemWorkspace.create(root / "work", "task-a")
            problem = MultiArmPlanningProblem.from_mapping(
                canonical_task("task-a", 1), joint_count=1
            )
            bad_semantic = dataset / "robot" / "bad-semantic.yaml"
            bad_semantic.write_text(
                yaml.safe_dump(
                    {
                        "joint_names": ["wrong_joint"],
                        "base_link": "base_link",
                        "tip_link": "tip_link",
                    }
                ),
                encoding="utf-8",
            )
            bad_exporter = MoveItProblemExporter(
                dataset / "robot" / "robot.urdf",
                bad_semantic,
                config_dir=create_moveit_config(
                    dataset / "robot" / "bad-moveit-config", ("wrong_joint",)
                ),
                model_version="test-v1",
                resource_digest="sha256:test-resource-closure",
            )

            with self.assertRaisesRegex(ExportError, "ordered active"):
                bad_exporter.export(problem, workspace)

            self.assertEqual(list(workspace.moveit_dir.iterdir()), [])
            self.assertFalse((workspace.root / "manifest.json").exists())
            good_exporter = MoveItProblemExporter(
                dataset / "robot" / "robot.urdf",
                dataset / "robot" / "semantic.yaml",
                config_dir=dataset / "robot" / "moveit_config",
                model_version="test-v1",
                resource_digest="sha256:test-resource-closure",
            )
            good_exporter.export(problem, workspace)
            self.assertTrue((workspace.root / "manifest.json").is_file())

    def test_export_uses_model_snapshot_from_exporter_construction(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset")
            urdf_path = dataset / "robot" / "robot.urdf"
            exporter = MoveItProblemExporter(
                urdf_path,
                dataset / "robot" / "semantic.yaml",
                config_dir=dataset / "robot" / "moveit_config",
                model_version="test-v1",
                resource_digest="sha256:test-resource-closure",
            )
            urdf_path.write_text("invalid after exporter construction", encoding="utf-8")
            for filename in (
                "planner.json",
                "joint_limits.yaml",
                "kinematics.yaml",
                "ompl_planning.yaml",
            ):
                (dataset / "robot" / "moveit_config" / filename).write_text(
                    "invalid after exporter construction", encoding="utf-8"
                )
            workspace = ProblemWorkspace.create(root / "work", "task-a")
            problem = MultiArmPlanningProblem.from_mapping(
                canonical_task("task-a", 1), joint_count=1
            )

            exporter.export(problem, workspace)

            self.assertEqual(
                ET.parse(workspace.moveit_dir / "robot.urdf").getroot().get("name"),
                "mapi_1_arm",
            )
            planner = json.loads((workspace.input_dir / "planner.json").read_text())
            self.assertEqual(planner["method"]["name"], "test-planner")
            limits = yaml.safe_load(
                (workspace.moveit_dir / "joint_limits.yaml").read_text()
            )
            self.assertIn("arm_0_joint_1", limits["joint_limits"])

    def test_mismatched_reference_joint_limits_are_rejected_at_construction(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset")
            config_dir = dataset / "robot" / "moveit_config"
            with (config_dir / "joint_limits.yaml").open("w", encoding="utf-8") as stream:
                yaml.safe_dump({"joint_limits": {"wrong_joint": {}}}, stream)

            with self.assertRaisesRegex(ExportError, "exactly the semantic joints"):
                MoveItProblemExporter(
                    dataset / "robot" / "robot.urdf",
                    dataset / "robot" / "semantic.yaml",
                    config_dir=config_dir,
                    model_version="test-v1",
                    resource_digest="sha256:test-resource-closure",
                )

    def test_duplicate_group_names_are_rejected_before_export(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dataset = create_dataset(root / "dataset")
            semantic_path = dataset / "robot" / "duplicate-groups.yaml"
            semantic_path.write_text(
                yaml.safe_dump(
                    {
                        "joint_names": ["joint_1"],
                        "base_link": "base_link",
                        "tip_link": "tip_link",
                        "group_name_template": "arm",
                    }
                ),
                encoding="utf-8",
            )
            exporter = MoveItProblemExporter(
                dataset / "robot" / "robot.urdf",
                semantic_path,
                config_dir=dataset / "robot" / "moveit_config",
                model_version="test-v1",
                resource_digest="sha256:test-resource-closure",
            )
            workspace = ProblemWorkspace.create(root / "work", "task-a")
            problem = MultiArmPlanningProblem.from_mapping(
                canonical_task("task-a", 2), joint_count=1
            )

            with self.assertRaisesRegex(ExportError, "group names"):
                exporter.export(problem, workspace)

            self.assertEqual(list(workspace.moveit_dir.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
