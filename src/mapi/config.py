"""Configuration objects and command-line parsing for dataset selection."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

import yaml  # type: ignore

from .errors import ConfigurationError


@dataclass(frozen=True)
class DatasetQuery:
    """A deterministic query over a dataset's lightweight index."""

    arm_counts: tuple[int, ...] = ()
    num_samples: int | None = None
    samples_per_arm_count: tuple[tuple[int, int], ...] = ()
    task_ids: tuple[str, ...] = ()
    shuffle: bool = False
    seed: int = 0

    def __post_init__(self) -> None:
        if any(count <= 0 for count in self.arm_counts):
            raise ConfigurationError("arm_counts must be positive")
        if self.num_samples is not None and self.num_samples <= 0:
            raise ConfigurationError("num_samples must be positive")
        if any(arms <= 0 or samples <= 0 for arms, samples in self.samples_per_arm_count):
            raise ConfigurationError("samples_per_arm_count values must be positive")
        if self.num_samples is not None and self.samples_per_arm_count:
            raise ConfigurationError("num_samples and samples_per_arm_count are mutually exclusive")
        if self.arm_counts and any(
            count not in self.arm_counts for count, _ in self.samples_per_arm_count
        ):
            raise ConfigurationError("samples_per_arm_count must be a subset of arm_counts")
        if self.task_ids and (self.num_samples is not None or self.samples_per_arm_count):
            raise ConfigurationError("task_ids cannot be combined with sample limits")
        if len(set(self.task_ids)) != len(self.task_ids):
            raise ConfigurationError("task_ids must be unique")

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any] | None) -> "DatasetQuery":
        data = data or {}
        per_arm = data.get("samples_per_arm_count") or {}
        if not isinstance(per_arm, Mapping):
            raise ConfigurationError("samples_per_arm_count must be a mapping")
        return cls(
            arm_counts=tuple(int(value) for value in data.get("arm_counts", ())),
            num_samples=(None if data.get("num_samples") is None else int(data["num_samples"])),
            samples_per_arm_count=tuple(sorted((int(k), int(v)) for k, v in per_arm.items())),
            task_ids=tuple(str(value) for value in data.get("task_ids", ())),
            shuffle=bool(data.get("shuffle", False)),
            seed=int(data.get("seed", 0)),
        )


@dataclass(frozen=True)
class RunConfig:
    """Top-level configuration needed by the 7.15 input pipeline."""

    dataset_path: Path
    query: DatasetQuery

    def __post_init__(self) -> None:
        if not self.dataset_path:
            raise ConfigurationError("dataset_path is required")

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "RunConfig":
        if not isinstance(data, Mapping) or not data.get("dataset_path"):
            raise ConfigurationError("dataset_path is required")
        return cls(
            dataset_path=Path(str(data["dataset_path"])).expanduser(),
            query=DatasetQuery.from_mapping(data.get("query")),
        )


def _parse_per_arm(value: str) -> dict[int, int]:
    result: dict[int, int] = {}
    try:
        for item in value.split(","):
            arm_count, sample_count = item.split("=", 1)
            result[int(arm_count)] = int(sample_count)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected values such as 2=100,3=50") from exc
    return result


def add_run_config_arguments(parser: argparse.ArgumentParser) -> None:
    """Add the shared dataset and query arguments to a CLI parser."""

    parser.add_argument("--config", type=Path, help="YAML run configuration")
    parser.add_argument("--dataset-path", type=Path)
    parser.add_argument("--arm-counts", type=int, nargs="+")
    parser.add_argument("--num-samples", type=int)
    parser.add_argument("--samples-per-arm-count", type=_parse_per_arm)
    parser.add_argument("--task-id", dest="task_ids", action="append")
    parser.add_argument("--shuffle", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--seed", type=int)


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Select MAPI planning problems")
    add_run_config_arguments(parser)
    return parser


def run_config_from_namespace(args: argparse.Namespace) -> RunConfig:
    """Load YAML and apply shared dataset/query arguments from a namespace."""

    raw: dict[str, Any] = {}
    if args.config:
        with args.config.open("r", encoding="utf-8") as stream:
            loaded = yaml.safe_load(stream) or {}
        if not isinstance(loaded, dict):
            raise ConfigurationError("run configuration must be a mapping")
        raw.update(loaded)
    if args.dataset_path is not None:
        raw["dataset_path"] = str(args.dataset_path)
    query = dict(raw.get("query") or {})
    for key in (
        "arm_counts",
        "num_samples",
        "samples_per_arm_count",
        "task_ids",
        "shuffle",
        "seed",
    ):
        value = getattr(args, key)
        if value is not None:
            query[key] = value
    raw["query"] = query
    return RunConfig.from_mapping(raw)


def parse_run_config(argv: Sequence[str] | None = None) -> RunConfig:
    """Load YAML first, then apply only explicitly provided CLI values."""
    args = build_argument_parser().parse_args(argv)
    return run_config_from_namespace(args)
