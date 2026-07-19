"""Small fixtures that avoid reading the production-sized dataset."""

from __future__ import annotations

import json
import hashlib
from pathlib import Path
import sqlite3

import yaml


URDF = """<?xml version="1.0"?>
<robot name="test_arm">
  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
  <link name="world"/>
  <link name="base_link">
    <visual><geometry><mesh filename="meshes/link.stl"/></geometry></visual>
  </link>
  <link name="tip_link"/>
  <joint name="joint_1" type="revolute">
    <parent link="base_link"/><child link="tip_link"/>
    <axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <joint name="world_joint" type="fixed">
    <parent link="world"/><child link="base_link"/>
  </joint>
</robot>
"""

SEMANTIC = {
    "joint_names": ["joint_1"],
    "base_link": "base_link",
    "tip_link": "tip_link",
    "group_name_template": "arm_{index}",
    "disable_collisions": [
        {"link1": "base_link", "link2": "tip_link", "reason": "Adjacent"}
    ],
}


def create_moveit_config(root: Path, joint_names: tuple[str, ...] = ("joint_1",)) -> Path:
    """Create compact single-arm templates for exporter tests."""
    root.mkdir(parents=True)
    (root / "planner.json").write_text(
        json.dumps(
            {
                "schema_version": "1.0",
                "method": {"name": "test-planner", "version": "test-v1"},
                "random_seed": 7,
            }
        ),
        encoding="utf-8",
    )
    with (root / "joint_limits.yaml").open("w", encoding="utf-8") as stream:
        yaml.safe_dump(
            {
                "joint_limits": {
                    name: {
                        "has_velocity_limits": True,
                        "max_velocity": 1.0,
                        "has_acceleration_limits": True,
                        "max_acceleration": 2.0,
                    }
                    for name in joint_names
                }
            },
            stream,
            sort_keys=False,
        )
    with (root / "kinematics.yaml").open("w", encoding="utf-8") as stream:
        yaml.safe_dump(
            {"arm": {"kinematics_solver": "test/KinematicsPlugin"}},
            stream,
            sort_keys=False,
        )
    with (root / "ompl_planning.yaml").open("w", encoding="utf-8") as stream:
        yaml.safe_dump(
            {
                "planning_plugins": ["ompl_interface/OMPLPlanner"],
                "planner_configs": {
                    "RRTConnect": {"type": "geometric::RRTConnect"}
                },
                "arm": {"planner_configs": ["RRTConnect"]},
            },
            stream,
            sort_keys=False,
        )
    return root


def canonical_task(task_id: str, arm_count: int) -> dict:
    return {
        "schema_version": "1.0",
        "task_id": task_id,
        "arms": [
            {
                "base_pose": {
                    "frame_id": "world",
                    "position": [float(index), 0.0, 0.0],
                    "orientation": [0.0, 0.0, 0.0, 1.0],
                },
                "start_state": [0.0],
                "goal": {"type": "joint", "positions": [1.0]},
            }
            for index in range(arm_count)
        ],
    }


def create_dataset(root: Path, counts: tuple[int, ...] = (1, 2, 2, 3)) -> Path:
    robot = root / "robot"
    tasks = root / "tasks"
    (robot / "meshes").mkdir(parents=True)
    tasks.mkdir()
    (robot / "robot.urdf").write_text(URDF, encoding="utf-8")
    (robot / "meshes" / "link.stl").write_text("solid link\nendsolid link\n", encoding="utf-8")
    with (robot / "semantic.yaml").open("w", encoding="utf-8") as stream:
        yaml.safe_dump(SEMANTIC, stream)
    create_moveit_config(robot / "moveit_config")
    manifest = {
        "schema_version": "1.0",
        "index_schema_version": "1.0",
        "world_frame": "world",
        "units": {"length": "meter", "angle": "radian"},
        "index": "index.sqlite",
        "robot": {
            "model_version": "test-v1",
            "resource_digest": "sha256:test-resource-closure",
            "urdf": "robot/robot.urdf",
            "semantic": "robot/semantic.yaml",
        },
    }
    with (root / "dataset.yaml").open("w", encoding="utf-8") as stream:
        yaml.safe_dump(manifest, stream)

    connection = sqlite3.connect(root / "index.sqlite")
    connection.execute(
        "CREATE TABLE tasks ("
        "task_id TEXT PRIMARY KEY, relative_path TEXT NOT NULL, "
        "arm_count INTEGER NOT NULL, schema_valid INTEGER NOT NULL, "
        "file_size INTEGER NOT NULL, mtime_ns INTEGER NOT NULL, "
        "schema_version TEXT NOT NULL, content_sha256 TEXT NOT NULL)"
    )
    connection.execute("CREATE TABLE metadata (key TEXT PRIMARY KEY, value TEXT NOT NULL)")
    connection.executemany(
        "INSERT INTO metadata VALUES (?, ?)",
        (("schema_version", "1.0"), ("status", "complete")),
    )
    for index, arm_count in enumerate(counts):
        task_id = f"task-{index}"
        relative = f"tasks/{task_id}.json"
        task_path = root / relative
        task_path.write_text(json.dumps(canonical_task(task_id, arm_count)), encoding="utf-8")
        encoded = task_path.read_bytes()
        stat = task_path.stat()
        connection.execute(
            "INSERT INTO tasks VALUES (?, ?, ?, 1, ?, ?, ?, ?)",
            (
                task_id,
                relative,
                arm_count,
                stat.st_size,
                stat.st_mtime_ns,
                "1.0",
                hashlib.sha256(encoded).hexdigest(),
            ),
        )
    connection.commit()
    connection.close()
    return root
