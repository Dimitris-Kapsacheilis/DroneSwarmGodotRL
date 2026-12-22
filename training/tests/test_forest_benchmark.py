import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from forest_benchmark import write_report


class ForestBenchmarkTest(unittest.TestCase):
    def test_manifest(self):
        suite = json.loads((Path(__file__).resolve().parents[1] / "experiments/forest_coverage_100_v2.json").read_text())
        self.assertEqual(suite["max_episode_timesteps"], 12000)
        profiles = suite["profiles"]
        self.assertEqual([p["id"] for p in profiles], list(range(100)))
        self.assertEqual([p["seed"] for p in profiles], list(range(8000000, 8000100)))
        self.assertEqual(len({(p["trees"], p["height"], p["width"]) for p in profiles}), 100)
        self.assertEqual(suite["nfz_count"], 0)

    def test_report_and_pairing(self):
        profiles = [{"seed": i, "trees": 8, "height": "short", "width": "thin"} for i in range(2)]
        rows = [dict(seed=i, scenario="forest", episode=1, layout_hash=str(i), start_state_hash=str(i),
                     coverage_pct=40, is_success=False, hit_obstacle=False, hit_teammate=False,
                     mean_drone_return=10) for i in range(2)]
        better = [dict(r, coverage_pct=60) for r in rows]
        totals = {("forest", "a"): rows, ("forest", "b"): better}
        with tempfile.TemporaryDirectory() as directory:
            write_report(Path(directory), {"profiles": profiles}, totals, [("A", "a"), ("B", "b")])
            self.assertIn("| 1 | B | 60.00%", (Path(directory) / "forest_report.md").read_text())
            self.assertIn("same 2 maps", (Path(directory) / "forest_report.md").read_text())
            with self.assertRaises(ValueError):
                write_report(Path(directory), {"profiles": profiles}, {("forest", "a"): rows + [rows[0]]}, [("A", "a")])
            better[0]["layout_hash"] = "different"
            with self.assertRaises(ValueError):
                write_report(Path(directory), {"profiles": profiles}, totals, [("A", "a"), ("B", "b")])
