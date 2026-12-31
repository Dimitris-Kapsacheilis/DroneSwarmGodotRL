import unittest

from moving_obstacle_probe_eval import summarize


def probes():
    return [{"seed": 1, "kind": kind,
             "actions": [{"safe": kind != "crossing", "forward": 1} for _ in range(27)]}
            for kind in ("crossing", "receding", "stationary")]


class ProbeSummaryTests(unittest.TestCase):
    def test_metrics_and_pairing(self):
        result = summarize(probes(), [0, 0, 0])
        self.assertEqual(result["crossing"]["unsafe_fraction"], 1)
        self.assertEqual(result["receding"]["safe_forward_fraction"], 1)
        self.assertEqual(result["crossing_receding_action_change_fraction"], 0)

    def test_reject_incomplete_or_duplicate_pairs(self):
        with self.assertRaises(ValueError):
            summarize(probes()[:2], [0, 0])
        with self.assertRaises(ValueError):
            summarize(probes() + probes(), [0] * 6)

    def test_reject_invalid_actions(self):
        with self.assertRaises(ValueError):
            summarize(probes(), [27, 0, 0])


if __name__ == "__main__":
    unittest.main()
