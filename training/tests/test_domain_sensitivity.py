import csv
import json
import tempfile
import unittest
from pathlib import Path

from domain_sensitivity import load_profiles, read_episodes, write_comparison


class SensitivityTests(unittest.TestCase):
    def test_profiles_and_pairing(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            config = path / "profiles.json"
            config.write_text(json.dumps([{"name": "ref", "severity": 0}, {"name": "test", "severity": 1}]))
            profiles = load_profiles(config)
            base = {"scenario": "forest", "seed": "1", "episode": "1", "layout_hash": "a",
                    "start_state_hash": "b", "coverage_pct": "50", "is_success": "False"}
            file = path / "episodes.csv"
            with file.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=base)
                writer.writeheader()
                writer.writerow(base)
            ref = read_episodes(file)
            other = {key: {**row, "coverage_pct": "60", "layout_hash": "changed"} for key, row in ref.items()}
            write_comparison(path, profiles, [ref, other])
            summary = json.loads((path / "summary.json").read_text())
            self.assertEqual(summary[1]["mean_differences"]["coverage_pct"], 10)
            self.assertEqual(summary[1]["matching_layouts_and_starts"], 0)
            self.assertEqual(summary[1]["paired_mean_differences"], {})
            self.assertEqual(summary[0]["paired_mean_differences"]["coverage_pct"], 0)
            with self.assertRaises(ValueError):
                write_comparison(path, profiles, [ref, {}])

    def test_reject_invalid_severity(self):
        with tempfile.TemporaryDirectory() as temp:
            config = Path(temp) / "profiles.json"
            config.write_text('[{"name":"ref","severity":0},{"name":"bad","severity":2}]')
            with self.assertRaises(ValueError):
                load_profiles(config)


if __name__ == "__main__":
    unittest.main()
