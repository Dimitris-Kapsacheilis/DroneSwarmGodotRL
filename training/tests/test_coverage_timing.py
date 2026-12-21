import unittest
from coverage_timing import CoverageTiming

class CoverageTimingTests(unittest.TestCase):
    def test_terminal_outcomes_keep_missing_thresholds(self):
        for terminal_count in (95, 70, 80):  # success, collision, timeout
            timing = CoverageTiming()
            timing.observe(1, 50, 100)
            timing.observe(2, terminal_count, 100)
            self.assertEqual(timing.result(2, 1)["first_95_tick"], 2 if terminal_count >= 95 else None)

    def test_terminal_and_missing_thresholds(self):
        timing = CoverageTiming()
        for tick, count in enumerate([60, 65, 80, 80, 80, 90]):
            timing.observe(tick, count, 100)
        result = timing.result(5, 0.1)
        self.assertEqual(result["ticks_65_to_80"], 1)
        self.assertIsNone(result["ticks_80_to_95"])
        self.assertEqual(result["longest_zero_discovery_after_80"], 2)
        self.assertEqual(result["new_voxels_per_second"], 60)
    
    def test_throughput_uses_time_between_observations(self):
        timing = CoverageTiming()
        timing.observe(1, 10, 100)
        timing.observe(3, 18, 100)
        self.assertEqual(timing.result(3, 0.5)["new_voxels_per_second"], 8)
        self.assertIsNone(CoverageTiming().result(1, 0.5)["new_voxels_per_second"])

if __name__ == "__main__":
    unittest.main()
