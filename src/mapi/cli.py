"""Small inspection CLI for the 7.15 dataset-loading milestone."""

from __future__ import annotations

import json
import sys
from typing import Sequence

from .config import parse_run_config
from .dataset import MultiArmPlanningDataset


def main(argv: Sequence[str] | None = None) -> int:
    config = parse_run_config(argv)
    dataset = MultiArmPlanningDataset(config.dataset_path)
    sys.stdout.write("[")
    for index, item in enumerate(dataset.iter_selected(config.query)):
        if index:
            sys.stdout.write(",")
        json.dump(
            {"task_id": item.task_id, "arm_count": item.arm_count, "path": item.relative_path},
            sys.stdout,
            ensure_ascii=False,
        )
    sys.stdout.write("]\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
