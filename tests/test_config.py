from __future__ import annotations

from pathlib import Path
import tempfile
import unittest

import yaml

from mapi.config import DatasetQuery, parse_run_config
from mapi.errors import ConfigurationError


class ConfigTests(unittest.TestCase):
    def test_cli_overrides_yaml(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "run.yaml"
            path.write_text(
                yaml.safe_dump(
                    {
                        "dataset_path": "/from/config",
                        "query": {"arm_counts": [2], "num_samples": 10, "seed": 1},
                    }
                ),
                encoding="utf-8",
            )
            config = parse_run_config(
                ["--config", str(path), "--dataset-path", "/from/cli", "--seed", "9"]
            )

        self.assertEqual(config.dataset_path, Path("/from/cli"))
        self.assertEqual(config.query.arm_counts, (2,))
        self.assertEqual(config.query.num_samples, 10)
        self.assertEqual(config.query.seed, 9)

    def test_sample_limit_modes_are_exclusive(self) -> None:
        with self.assertRaises(ConfigurationError):
            DatasetQuery(num_samples=1, samples_per_arm_count=((2, 1),))


if __name__ == "__main__":
    unittest.main()
