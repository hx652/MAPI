"""Generate a namespaced fixed-base MoveIt robot model for one problem."""

from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
from typing import Any, Mapping
import xml.etree.ElementTree as ET

import yaml  # type: ignore

from .base import ProblemExporter
from ..errors import ExportError
from ..model import EndEffectorPoseGoal, MultiArmPlanningProblem, Pose
from ..workspace import ProblemWorkspace


def _quaternion_to_rpy(quaternion: tuple[float, float, float, float]) -> tuple[float, float, float]:
    x, y, z, w = quaternion
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _numbers(values: tuple[float, ...]) -> str:
    return " ".join(format(value, ".17g") for value in values)


class MoveItProblemExporter(ProblemExporter):
    """Translate one canonical problem into a complete MoveIt planner workspace."""

    def __init__(
        self,
        robot_urdf: Path | str,
        semantic_config: Path | str,
        *,
        config_dir: Path | str,
        model_version: str,
        resource_digest: str,
        world_frame: str = "world",
    ):
        self.robot_urdf = Path(robot_urdf).resolve()
        self.semantic_config = Path(semantic_config).resolve()
        self.config_dir = Path(config_dir).resolve()
        self.model_version = model_version
        self.resource_digest = resource_digest
        self.world_frame = world_frame
        if not resource_digest:
            raise ExportError("resource_digest is required for reproducible export")
        if not self.robot_urdf.is_file() or not self.semantic_config.is_file():
            raise ExportError("MoveIt exporter requires an existing URDF and semantic config")
        if not self.config_dir.is_dir():
            raise ExportError("MoveIt exporter requires an existing reference config directory")
        try:
            self._urdf_bytes = self.robot_urdf.read_bytes()
            self._semantic_bytes = self.semantic_config.read_bytes()
            semantic = yaml.safe_load(self._semantic_bytes.decode("utf-8")) or {}
            self._planner_bytes = (self.config_dir / "planner.json").read_bytes()
            self._joint_limits_bytes = (self.config_dir / "joint_limits.yaml").read_bytes()
            self._kinematics_bytes = (self.config_dir / "kinematics.yaml").read_bytes()
            self._ompl_bytes = (self.config_dir / "ompl_planning.yaml").read_bytes()
            planner = json.loads(self._planner_bytes.decode("utf-8"))
            joint_limits = yaml.safe_load(self._joint_limits_bytes.decode("utf-8")) or {}
            kinematics = yaml.safe_load(self._kinematics_bytes.decode("utf-8")) or {}
            ompl = yaml.safe_load(self._ompl_bytes.decode("utf-8")) or {}
        except (
            OSError,
            UnicodeDecodeError,
            json.JSONDecodeError,
            yaml.YAMLError,
        ) as exc:
            raise ExportError(
                f"cannot read source robot model or reference config: {exc}"
            ) from exc
        if not isinstance(semantic, Mapping):
            raise ExportError("semantic config must be a mapping")
        self.semantic = semantic
        self.planner = self._require_mapping(planner, "planner.json")
        self.joint_limits = self._require_mapping(joint_limits, "joint_limits.yaml")
        self.kinematics = self._require_mapping(kinematics, "kinematics.yaml")
        self.ompl = self._require_mapping(ompl, "ompl_planning.yaml")
        self._validate_semantic()
        self._validate_reference_config()

    @staticmethod
    def _require_mapping(value: Any, filename: str) -> Mapping[str, Any]:
        if not isinstance(value, Mapping):
            raise ExportError(f"{filename} must contain a mapping")
        return value

    def _validate_semantic(self) -> None:
        for field in ("joint_names", "base_link", "tip_link"):
            if not self.semantic.get(field):
                raise ExportError(f"semantic config requires {field}")
        if not isinstance(self.semantic["joint_names"], list):
            raise ExportError("semantic joint_names must be an array")
        disabled = self.semantic.get("disable_collisions", [])
        if not isinstance(disabled, list):
            raise ExportError("disable_collisions must be an array")
        try:
            group_name = str(self.semantic.get("group_name_template", "arm_{index}")).format(
                index=0
            )
        except (KeyError, IndexError, ValueError) as exc:
            raise ExportError("group_name_template must support only the {index} field") from exc
        if not group_name:
            raise ExportError("group_name_template must produce a non-empty name")
        self._urdf_sha256 = hashlib.sha256(self._urdf_bytes).hexdigest()
        self._semantic_sha256 = hashlib.sha256(self._semantic_bytes).hexdigest()

    def _validate_reference_config(self) -> None:
        """Validate the single-arm templates before any workspace is touched."""
        method = self.planner.get("method")
        if (
            not isinstance(method, Mapping)
            or not method.get("name")
            or not method.get("version")
        ):
            raise ExportError("planner.json requires method.name and method.version")

        source_group = str(self.semantic.get("source_group", "arm"))
        if not source_group:
            raise ExportError("semantic source_group must be non-empty")
        self.source_group = source_group

        limits = self.joint_limits.get("joint_limits")
        if not isinstance(limits, Mapping):
            raise ExportError("joint_limits.yaml requires a joint_limits mapping")
        expected_joints = {str(name) for name in self.semantic["joint_names"]}
        actual_joints = {str(name) for name in limits}
        if actual_joints != expected_joints:
            raise ExportError(
                "joint_limits.yaml must define exactly the semantic joints; "
                f"expected {sorted(expected_joints)}, got {sorted(actual_joints)}"
            )
        if any(not isinstance(settings, Mapping) for settings in limits.values()):
            raise ExportError("each joint_limits entry must be a mapping")
        if not isinstance(self.kinematics.get(source_group), Mapping):
            raise ExportError(
                f"kinematics.yaml requires the source group {source_group!r}"
            )
        if not isinstance(self.ompl.get(source_group), Mapping):
            raise ExportError(
                f"ompl_planning.yaml requires the source group {source_group!r}"
            )

    def export(self, problem: MultiArmPlanningProblem, workspace: ProblemWorkspace) -> None:
        if any(arm.base_pose.frame_id != self.world_frame for arm in problem.arms):
            raise ExportError(
                f"fixed-base export requires every base pose in frame {self.world_frame!r}"
            )
        unsupported_goal_frames = {
            arm.goal.pose.frame_id
            for arm in problem.arms
            if isinstance(arm.goal, EndEffectorPoseGoal)
            and arm.goal.pose.frame_id != self.world_frame
        }
        if unsupported_goal_frames:
            raise ExportError(
                "MoveIt export currently requires end-effector goals in the world frame; "
                f"got {sorted(unsupported_goal_frames)}"
            )
        group_names = self._group_names(problem.arm_count)
        self._ensure_empty_input(workspace)
        staging_input = workspace.root / ".input-staging"
        staging_moveit = staging_input / "moveit"
        staging_manifest = workspace.root / ".manifest-staging.json"
        try:
            staging_moveit.mkdir(parents=True, exist_ok=False)
            resources = staging_moveit / "resources"
            resources.symlink_to(self.robot_urdf.parent, target_is_directory=True)
            urdf_path = staging_moveit / "robot.urdf"
            srdf_path = staging_moveit / "robot.srdf"
            self._write_urdf(problem, urdf_path)
            mapping = self._write_srdf_and_mapping(problem, srdf_path, group_names)
            self._write_json(staging_input / "problem.json", problem.to_mapping())
            self._write_json(staging_input / "planner.json", self.planner)
            self._write_json(staging_moveit / "mapping.json", mapping)
            self._write_yaml(
                staging_moveit / "joint_limits.yaml",
                self._expanded_joint_limits(problem.arm_count),
            )
            self._write_yaml(
                staging_moveit / "kinematics.yaml",
                self._expanded_group_config(self.kinematics, group_names),
            )
            self._write_yaml(
                staging_moveit / "ompl_planning.yaml",
                self._expanded_group_config(self.ompl, group_names),
            )
            self._write_json(
                staging_manifest,
                {
                    "protocol_version": "1.0",
                    "task_id": problem.task_id,
                    "backend": "moveit",
                    "model_version": self.model_version,
                    "resource_digest": self.resource_digest,
                    "source_sha256": {
                        "urdf": self._urdf_sha256,
                        "semantic": self._semantic_sha256,
                        "planner": hashlib.sha256(self._planner_bytes).hexdigest(),
                        "joint_limits": hashlib.sha256(
                            self._joint_limits_bytes
                        ).hexdigest(),
                        "kinematics": hashlib.sha256(self._kinematics_bytes).hexdigest(),
                        "ompl_planning": hashlib.sha256(self._ompl_bytes).hexdigest(),
                    },
                    "input": {
                        "problem": "input/problem.json",
                        "planner": "input/planner.json",
                        "urdf": "input/moveit/robot.urdf",
                        "srdf": "input/moveit/robot.srdf",
                        "mapping": "input/moveit/mapping.json",
                        "joint_limits": "input/moveit/joint_limits.yaml",
                        "kinematics": "input/moveit/kinematics.yaml",
                        "planning_pipeline": "input/moveit/ompl_planning.yaml",
                        "resources": "input/moveit/resources",
                    },
                },
            )
            workspace.moveit_dir.rmdir()
            workspace.input_dir.rmdir()
            staging_input.replace(workspace.input_dir)
            staging_manifest.replace(workspace.root / "manifest.json")
        except Exception as exc:
            self._restore_empty_input(workspace, staging_input, staging_manifest)
            raise ExportError(f"cannot export MoveIt problem {problem.task_id}: {exc}") from exc

    def _group_names(self, arm_count: int) -> tuple[str, ...]:
        template = str(self.semantic.get("group_name_template", "arm_{index}"))
        names = tuple(template.format(index=index) for index in range(arm_count))
        if len(set(names)) != len(names) or "all_arms" in names:
            raise ExportError("generated arm group names must be unique and differ from 'all_arms'")
        if any(not re.fullmatch(r"[A-Za-z][A-Za-z0-9_.-]*", name) for name in names):
            raise ExportError("generated arm group names contain invalid characters")
        return names

    def _expanded_joint_limits(self, arm_count: int) -> dict[str, Any]:
        """Namespace every single-arm joint while preserving global settings."""
        output = copy.deepcopy(dict(self.joint_limits))
        source_limits = self.joint_limits["joint_limits"]
        expanded: dict[str, Any] = {}
        for index in range(arm_count):
            prefix = f"arm_{index}_"
            for joint_name, settings in source_limits.items():
                expanded[prefix + str(joint_name)] = copy.deepcopy(settings)
        output["joint_limits"] = expanded
        return output

    def _expanded_group_config(
        self, template: Mapping[str, Any], group_names: tuple[str, ...]
    ) -> dict[str, Any]:
        """Replace the single-arm template group with all instantiated groups."""
        output = copy.deepcopy(dict(template))
        source_settings = output.pop(self.source_group)
        for group_name in group_names:
            output[group_name] = copy.deepcopy(source_settings)
        return output

    @staticmethod
    def _ensure_empty_input(workspace: ProblemWorkspace) -> None:
        if not workspace.moveit_dir.is_dir() or not workspace.input_dir.is_dir():
            raise ExportError("workspace does not have the expected input layout")
        input_entries = {path.name for path in workspace.input_dir.iterdir()}
        if (
            input_entries != {"moveit"}
            or any(workspace.moveit_dir.iterdir())
            or (workspace.root / "manifest.json").exists()
            or (workspace.root / ".input-staging").exists()
            or (workspace.root / ".manifest-staging.json").exists()
        ):
            raise ExportError("workspace input has already been populated")

    @staticmethod
    def _restore_empty_input(
        workspace: ProblemWorkspace, staging_input: Path, staging_manifest: Path
    ) -> None:
        """Rollback only paths proven empty or created by this export attempt."""
        if staging_input.exists():
            shutil.rmtree(staging_input)
        if staging_manifest.exists():
            staging_manifest.unlink()
        manifest = workspace.root / "manifest.json"
        if manifest.exists():
            manifest.unlink()
        if workspace.input_dir.exists():
            shutil.rmtree(workspace.input_dir)
        (workspace.input_dir / "moveit").mkdir(parents=True)

    def _write_urdf(self, problem: MultiArmPlanningProblem, target: Path) -> None:
        source = ET.fromstring(self._urdf_bytes)
        base_link = str(self.semantic["base_link"])
        source_links = {element.get("name") for element in source.findall("link")}
        if base_link not in source_links:
            raise ExportError(f"base_link {base_link!r} does not exist in URDF")
        tip_link = str(self.semantic["tip_link"])
        if tip_link not in source_links:
            raise ExportError(f"tip_link {tip_link!r} does not exist in URDF")

        # Export only the subtree rooted at base_link; source URDFs often add a world link.
        joints_by_parent: dict[str, list[ET.Element]] = {}
        for joint in source.findall("joint"):
            parent = joint.find("parent")
            if parent is not None and parent.get("link"):
                joints_by_parent.setdefault(str(parent.get("link")), []).append(joint)
        reachable_links = {base_link}
        reachable_joints: list[ET.Element] = []
        frontier = [base_link]
        while frontier:
            parent_name = frontier.pop()
            for joint in joints_by_parent.get(parent_name, []):
                child = joint.find("child")
                if child is None or not child.get("link"):
                    continue
                child_name = str(child.get("link"))
                reachable_joints.append(joint)
                if child_name not in reachable_links:
                    reachable_links.add(child_name)
                    frontier.append(child_name)
        if tip_link not in reachable_links:
            raise ExportError(f"tip_link {tip_link!r} is not below base_link {base_link!r}")
        parent_joint_by_child: dict[str, ET.Element] = {}
        for joint in reachable_joints:
            child = joint.find("child")
            if child is not None and child.get("link"):
                child_name = str(child.get("link"))
                if child_name in parent_joint_by_child:
                    raise ExportError(f"URDF has multiple parent joints for link {child_name!r}")
                parent_joint_by_child[child_name] = joint
        chain: list[ET.Element] = []
        current = tip_link
        while current != base_link:
            chain_joint = parent_joint_by_child.get(current)
            if chain_joint is None:
                raise ExportError(f"cannot find a joint chain from {base_link!r} to {tip_link!r}")
            chain.append(chain_joint)
            parent = chain_joint.find("parent")
            if parent is None or not parent.get("link"):
                raise ExportError("joint chain contains a joint without a parent link")
            current = str(parent.get("link"))
        chain.reverse()
        active_chain_names: list[str] = []
        for joint in chain:
            joint_type = joint.get("type")
            if joint_type == "fixed" or joint.find("mimic") is not None:
                continue
            if joint_type not in {"revolute", "continuous", "prismatic"}:
                raise ExportError(f"unsupported planning-chain joint type: {joint_type!r}")
            active_chain_names.append(str(joint.get("name")))
        semantic_joint_names = [str(name) for name in self.semantic["joint_names"]]
        if semantic_joint_names != active_chain_names:
            raise ExportError(
                "semantic joint_names must exactly match the ordered active base-to-tip chain: "
                f"{active_chain_names}"
            )
        for item in self.semantic.get("disable_collisions", []):
            if isinstance(item, Mapping):
                missing_links = {str(item.get("link1")), str(item.get("link2"))} - reachable_links
                if missing_links:
                    raise ExportError(
                        "disabled-collision links do not exist below base_link: "
                        f"{sorted(missing_links)}"
                    )

        output = ET.Element("robot", {"name": f"mapi_{problem.arm_count}_arm"})
        output.append(ET.Element("link", {"name": self.world_frame}))
        for material in source.findall("material"):
            output.append(copy.deepcopy(material))

        for index, arm in enumerate(problem.arms):
            prefix = f"arm_{index}_"
            mount = ET.SubElement(
                output,
                "joint",
                {"name": f"arm_{index}_mount_joint", "type": "fixed"},
            )
            ET.SubElement(mount, "parent", {"link": self.world_frame})
            ET.SubElement(mount, "child", {"link": prefix + base_link})
            rpy = _quaternion_to_rpy(arm.base_pose.orientation)
            ET.SubElement(
                mount,
                "origin",
                {"xyz": _numbers(arm.base_pose.position), "rpy": _numbers(rpy)},
            )
            for link in source.findall("link"):
                if link.get("name") not in reachable_links:
                    continue
                cloned = copy.deepcopy(link)
                cloned.set("name", prefix + str(cloned.get("name")))
                self._rewrite_mesh_paths(cloned)
                output.append(cloned)
            for joint in reachable_joints:
                cloned = copy.deepcopy(joint)
                cloned.set("name", prefix + str(cloned.get("name")))
                for element in cloned.iter():
                    if element.tag in {"parent", "child"} and element.get("link"):
                        element.set("link", prefix + str(element.get("link")))
                    elif element.tag == "mimic" and element.get("joint"):
                        element.set("joint", prefix + str(element.get("joint")))
                output.append(cloned)

        ET.indent(output, space="  ")
        ET.ElementTree(output).write(target, encoding="utf-8", xml_declaration=True)

    @staticmethod
    def _rewrite_mesh_paths(link: ET.Element) -> None:
        for mesh in link.iter("mesh"):
            filename = mesh.get("filename")
            if filename and "://" not in filename and not Path(filename).is_absolute():
                mesh.set("filename", f"resources/{filename}")

    def _write_srdf_and_mapping(
        self,
        problem: MultiArmPlanningProblem,
        target: Path,
        group_names: tuple[str, ...],
    ) -> dict[str, Any]:
        robot = ET.Element("robot", {"name": f"mapi_{problem.arm_count}_arm"})
        joint_names = tuple(str(name) for name in self.semantic["joint_names"])
        base_link = str(self.semantic["base_link"])
        tip_link = str(self.semantic["tip_link"])
        disabled = self.semantic.get("disable_collisions", [])
        mappings: list[dict[str, Any]] = []

        for index in range(problem.arm_count):
            prefix = f"arm_{index}_"
            group_name = group_names[index]
            group = ET.SubElement(robot, "group", {"name": group_name})
            ET.SubElement(
                group,
                "chain",
                {"base_link": prefix + base_link, "tip_link": prefix + tip_link},
            )
            for item in disabled:
                if not isinstance(item, Mapping) or not item.get("link1") or not item.get("link2"):
                    raise ExportError("each disable_collisions item requires link1 and link2")
                ET.SubElement(
                    robot,
                    "disable_collisions",
                    {
                        "link1": prefix + str(item["link1"]),
                        "link2": prefix + str(item["link2"]),
                        "reason": str(item.get("reason", "Adjacent")),
                    },
                )
            mappings.append(
                {
                    "index": index,
                    "group": group_name,
                    "joint_names": [prefix + name for name in joint_names],
                    "base_link": prefix + base_link,
                    "tip_link": prefix + tip_link,
                }
            )

        all_arms = ET.SubElement(robot, "group", {"name": "all_arms"})
        for mapping in mappings:
            ET.SubElement(all_arms, "group", {"name": mapping["group"]})
        ET.indent(robot, space="  ")
        ET.ElementTree(robot).write(target, encoding="utf-8", xml_declaration=True)
        return {
            "schema_version": "1.0",
            "world_frame": self.world_frame,
            "all_arms_group": "all_arms",
            "arms": mappings,
        }

    @staticmethod
    def _write_json(path: Path, data: Mapping[str, Any]) -> None:
        with path.open("x", encoding="utf-8") as stream:
            json.dump(data, stream, indent=2, ensure_ascii=False)
            stream.write("\n")

    @staticmethod
    def _write_yaml(path: Path, data: Mapping[str, Any]) -> None:
        with path.open("x", encoding="utf-8") as stream:
            yaml.safe_dump(data, stream, sort_keys=False)
