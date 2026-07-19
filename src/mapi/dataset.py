"""Index-backed, lazy loading for homogeneous multi-arm datasets."""

from __future__ import annotations

from contextlib import closing
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import random
import sqlite3
from typing import Any, Iterator, Mapping

import yaml  # type: ignore

from .config import DatasetQuery
from .errors import ConfigurationError, DatasetError
from .model import MultiArmPlanningProblem

DATASET_SCHEMA_VERSION = "1.0"


@dataclass(frozen=True)
class RobotModelSpec:
    """Dataset-level description shared by every homogeneous arm instance."""

    model_version: str
    resource_digest: str
    urdf_path: Path
    semantic_path: Path
    joint_names: tuple[str, ...]
    world_frame: str


@dataclass(frozen=True)
class DatasetManifest:
    schema_version: str
    index_schema_version: str
    index_path: Path
    robot: RobotModelSpec
    length_unit: str
    angle_unit: str


@dataclass(frozen=True)
class ProblemIndexEntry:
    """Small index record; the task JSON remains unloaded until requested."""

    task_id: str
    relative_path: str
    arm_count: int
    file_size: int
    mtime_ns: int
    schema_version: str
    content_sha256: str


def _safe_child(root: Path, relative: str, field: str) -> Path:
    candidate = (root / relative).resolve()
    try:
        candidate.relative_to(root.resolve())
    except ValueError as exc:
        raise ConfigurationError(f"{field} must stay inside the dataset root") from exc
    return candidate


def _load_manifest(root: Path) -> DatasetManifest:
    path = root / "dataset.yaml"
    if not path.is_file():
        raise ConfigurationError(f"dataset manifest does not exist: {path}")
    with path.open("r", encoding="utf-8") as stream:
        raw = yaml.safe_load(stream) or {}
    if not isinstance(raw, Mapping):
        raise ConfigurationError("dataset.yaml must contain a mapping")
    robot = raw.get("robot")
    if not isinstance(robot, Mapping):
        raise ConfigurationError("dataset.yaml must define robot")
    units = raw.get("units")
    if not isinstance(units, Mapping):
        raise ConfigurationError("dataset.yaml must define units")
    semantic_path = _safe_child(root, str(robot.get("semantic", "")), "robot.semantic")
    if not semantic_path.is_file():
        raise ConfigurationError(f"semantic configuration does not exist: {semantic_path}")
    with semantic_path.open("r", encoding="utf-8") as stream:
        semantic = yaml.safe_load(stream) or {}
    joint_names = semantic.get("joint_names") if isinstance(semantic, Mapping) else None
    if not isinstance(joint_names, list) or not joint_names:
        raise ConfigurationError("semantic.yaml must define non-empty joint_names")
    if len({str(name) for name in joint_names}) != len(joint_names):
        raise ConfigurationError("semantic joint_names must be unique")
    spec = RobotModelSpec(
        model_version=str(robot.get("model_version", "")),
        resource_digest=str(robot.get("resource_digest", "")),
        urdf_path=_safe_child(root, str(robot.get("urdf", "")), "robot.urdf"),
        semantic_path=semantic_path,
        joint_names=tuple(str(name) for name in joint_names),
        world_frame=str(raw.get("world_frame", "world")),
    )
    if not spec.model_version:
        raise ConfigurationError("robot.model_version is required")
    if not spec.resource_digest:
        raise ConfigurationError("robot.resource_digest is required")
    if not spec.urdf_path.is_file():
        raise ConfigurationError(f"robot URDF does not exist: {spec.urdf_path}")
    return DatasetManifest(
        schema_version=str(raw.get("schema_version", "")),
        index_schema_version=str(raw.get("index_schema_version", "")),
        index_path=_safe_child(root, str(raw.get("index", "index.sqlite")), "index"),
        robot=spec,
        length_unit=str(units.get("length", "")),
        angle_unit=str(units.get("angle", "")),
    )


class MultiArmPlanningDataset:
    """Select problems through SQLite and load only selected JSON files."""

    def __init__(self, root: Path | str):
        self.root = Path(root).expanduser().resolve()
        self.manifest = _load_manifest(self.root)
        if self.manifest.schema_version != DATASET_SCHEMA_VERSION:
            raise ConfigurationError(
                f"unsupported dataset schema_version: {self.manifest.schema_version!r}"
            )
        if (self.manifest.length_unit, self.manifest.angle_unit) != ("meter", "radian"):
            raise ConfigurationError(
                "dataset units must be length=meter and angle=radian for MoveIt compatibility"
            )
        if not self.manifest.index_path.is_file():
            raise ConfigurationError(f"dataset index does not exist: {self.manifest.index_path}")
        self._verify_index_schema()

    def _connect(self) -> sqlite3.Connection:
        uri = f"file:{self.manifest.index_path.as_posix()}?mode=ro"
        connection = sqlite3.connect(uri, uri=True)
        connection.row_factory = sqlite3.Row
        return connection

    def _verify_index_schema(self) -> None:
        required = {
            "task_id",
            "relative_path",
            "arm_count",
            "schema_valid",
            "file_size",
            "mtime_ns",
            "schema_version",
            "content_sha256",
        }
        try:
            with closing(self._connect()) as connection:
                columns = {row[1] for row in connection.execute("PRAGMA table_info(tasks)")}
                metadata_columns = {
                    row[1] for row in connection.execute("PRAGMA table_info(metadata)")
                }
                metadata = (
                    dict(connection.execute("SELECT key, value FROM metadata"))
                    if {"key", "value"}.issubset(metadata_columns)
                    else {}
                )
        except sqlite3.Error as exc:
            raise ConfigurationError(f"cannot read dataset index: {exc}") from exc
        missing = required - columns
        if missing:
            raise ConfigurationError(f"index tasks table is missing columns: {sorted(missing)}")
        if not self.manifest.index_schema_version:
            raise ConfigurationError("dataset index_schema_version is required")
        if metadata.get("schema_version") != self.manifest.index_schema_version:
            raise ConfigurationError("dataset manifest and index schema versions differ")
        if metadata.get("status") not in {None, "complete"}:
            raise ConfigurationError(f"dataset index is not complete: {metadata.get('status')!r}")

    def summary(self) -> dict[int, int]:
        with closing(self._connect()) as connection:
            rows = connection.execute(
                "SELECT arm_count, COUNT(*) AS count FROM tasks "
                "WHERE schema_valid = 1 GROUP BY arm_count ORDER BY arm_count"
            )
            return {int(row["arm_count"]): int(row["count"]) for row in rows}

    def select(self, query: DatasetQuery) -> tuple[ProblemIndexEntry, ...]:
        if query.task_ids:
            return self._select_task_ids(query.task_ids, query.arm_counts)
        if query.samples_per_arm_count:
            selected: list[ProblemIndexEntry] = []
            for arm_count, limit in query.samples_per_arm_count:
                if query.arm_counts and arm_count not in query.arm_counts:
                    continue
                selected.extend(
                    self._select_filtered(
                        (arm_count,), limit, query.shuffle, query.seed + arm_count
                    )
                )
            return tuple(selected)
        return tuple(
            self._select_filtered(query.arm_counts, query.num_samples, query.shuffle, query.seed)
        )

    def iter_selected(self, query: DatasetQuery) -> Iterator[ProblemIndexEntry]:
        """Stream the common unbounded query while preserving richer selection modes."""
        if (
            not query.task_ids
            and not query.samples_per_arm_count
            and query.num_samples is None
            and not query.shuffle
        ):
            sql, params = self._base_sql(query.arm_counts)
            with closing(self._connect()) as connection:
                for row in connection.execute(sql + " ORDER BY task_id", params):
                    yield self._entry(row)
            return
        yield from self.select(query)

    def _base_sql(self, arm_counts: tuple[int, ...]) -> tuple[str, list[Any]]:
        sql = (
            "SELECT task_id, relative_path, arm_count, file_size, mtime_ns, "
            "schema_version, content_sha256 FROM tasks WHERE schema_valid = 1"
        )
        params: list[Any] = []
        if arm_counts:
            placeholders = ",".join("?" for _ in arm_counts)
            sql += f" AND arm_count IN ({placeholders})"
            params.extend(arm_counts)
        return sql, params

    @staticmethod
    def _entry(row: sqlite3.Row) -> ProblemIndexEntry:
        content_sha256 = row["content_sha256"]
        if not isinstance(content_sha256, str) or len(content_sha256) != 64:
            raise DatasetError(f"task {row['task_id']} has an invalid content_sha256")
        return ProblemIndexEntry(
            task_id=str(row["task_id"]),
            relative_path=str(row["relative_path"]),
            arm_count=int(row["arm_count"]),
            file_size=int(row["file_size"]),
            mtime_ns=int(row["mtime_ns"]),
            schema_version=str(row["schema_version"]),
            content_sha256=content_sha256,
        )

    def _select_filtered(
        self,
        arm_counts: tuple[int, ...],
        limit: int | None,
        shuffle: bool,
        seed: int,
    ) -> list[ProblemIndexEntry]:
        sql, params = self._base_sql(arm_counts)
        if not shuffle:
            sql += " ORDER BY task_id"
            if limit is not None:
                sql += " LIMIT ?"
                params.append(limit)
            with closing(self._connect()) as connection:
                return [self._entry(row) for row in connection.execute(sql, params)]
        rng = random.Random(seed)
        with closing(self._connect()) as connection:
            cursor = connection.execute(sql + " ORDER BY task_id", params)
            if limit is None:
                entries = [self._entry(row) for row in cursor]
                rng.shuffle(entries)
                return entries
            reservoir: list[ProblemIndexEntry] = []
            for index, row in enumerate(cursor):
                entry = self._entry(row)
                if index < limit:
                    reservoir.append(entry)
                else:
                    replacement = rng.randint(0, index)
                    if replacement < limit:
                        reservoir[replacement] = entry
            rng.shuffle(reservoir)
            return reservoir

    def _select_task_ids(
        self, task_ids: tuple[str, ...], arm_counts: tuple[int, ...]
    ) -> tuple[ProblemIndexEntry, ...]:
        by_id: dict[str, ProblemIndexEntry] = {}
        with closing(self._connect()) as connection:
            for offset in range(0, len(task_ids), 500):
                chunk = task_ids[offset : offset + 500]
                placeholders = ",".join("?" for _ in chunk)
                sql = (
                    "SELECT task_id, relative_path, arm_count, file_size, mtime_ns, "
                    "schema_version, content_sha256 FROM tasks "
                    f"WHERE schema_valid = 1 AND task_id IN ({placeholders})"
                )
                by_id.update(
                    (str(row["task_id"]), self._entry(row))
                    for row in connection.execute(sql, chunk)
                )
        missing = [task_id for task_id in task_ids if task_id not in by_id]
        if missing:
            raise DatasetError(f"tasks are missing or invalid: {missing}")
        entries = tuple(by_id[task_id] for task_id in task_ids)
        if arm_counts and any(entry.arm_count not in arm_counts for entry in entries):
            raise DatasetError("explicit task_ids do not satisfy arm_counts")
        return entries

    def load_problem(self, entry: ProblemIndexEntry | str) -> MultiArmPlanningProblem:
        if isinstance(entry, str):
            selected = self._select_task_ids((entry,), ())
            entry = selected[0]
        path = _safe_child(self.root, entry.relative_path, "task path")
        try:
            stat = path.stat()
            if stat.st_size != entry.file_size:
                raise DatasetError(
                    f"task {entry.task_id} changed after indexing; rebuild the dataset index"
                )
            encoded = path.read_bytes()
            actual = hashlib.sha256(encoded).hexdigest()
            if actual != entry.content_sha256:
                raise DatasetError(
                    f"task {entry.task_id} checksum differs from the dataset index"
                )
            raw = json.loads(encoded)
        except (OSError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            raise DatasetError(f"cannot load task {entry.task_id}: {exc}") from exc
        problem = MultiArmPlanningProblem.from_mapping(
            raw,
            joint_count=len(self.manifest.robot.joint_names),
            fallback_task_id=entry.task_id,
            legacy_frame_id=self.manifest.robot.world_frame,
        )
        if "arms" in raw and raw.get("schema_version") != entry.schema_version:
            raise DatasetError(
                f"task {entry.task_id} schema version differs from its index"
            )
        if problem.task_id != entry.task_id:
            raise DatasetError(
                f"task ID differs from its index: {problem.task_id!r} != {entry.task_id!r}"
            )
        if problem.arm_count != entry.arm_count:
            raise DatasetError(
                f"task {entry.task_id} arm count differs from its index: "
                f"{problem.arm_count} != {entry.arm_count}"
            )
        return problem

    def iter_problems(self, query: DatasetQuery) -> Iterator[MultiArmPlanningProblem]:
        for entry in self.iter_selected(query):
            yield self.load_problem(entry)
