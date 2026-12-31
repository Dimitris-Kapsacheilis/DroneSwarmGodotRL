import csv
import json
import tempfile
import unittest
from pathlib import Path

from fit_domain_profile import distance, evaluate, fit, read_trace


class EmpiricalFitTests(unittest.TestCase):
    def trace(self, path, shift=0):
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["timestamp", "vehicle_id", "initial_charge", "link_delay"])
            for t in range(3):
                for v in range(3):
                    writer.writerow([t, str(v), 0.4 + (v + t + shift) / 20, v + t])

    def test_fit_and_independent_evaluation(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            a, b, out = root / "a.csv", root / "b.csv", root / "profile.json"
            self.trace(a)
            self.trace(b, 2)
            meta = dict(calibration_source="synthetic fit", validation_source="synthetic holdout",
                        valid_from="2026-01-01", valid_until="2027-01-01",
                        reference_frame="vehicle", cadence="one second")
            fit(a, b, ["initial_charge", "link_delay"], meta, out)
            result = evaluate(out, b)
            self.assertTrue(result["holdout_matches_declared_hash"])
            self.assertGreater(result["metrics"]["initial_charge"]["wasserstein"], 0)
            self.assertAlmostEqual(result["correlations"]["initial_charge:link_delay"]["fit"], 1)
            with self.assertRaises(ValueError):
                evaluate(out, a)
            with self.assertRaises(FileExistsError):
                fit(a, b, ["initial_charge", "link_delay"], meta, out)

    def test_invalid_synchronization_and_ticks(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "trace.csv"
            path.write_text("timestamp,vehicle_id,link_delay\n0,a,1\n0,b,2\n0,c,3\n1,a,1\n")
            with self.assertRaises(ValueError):
                read_trace(path, ["link_delay"])
            path.write_text("timestamp,vehicle_id,link_delay\n0,a,1.5\n")
            with self.assertRaises(ValueError):
                read_trace(path, ["link_delay"])

    def test_distance_unequal_samples(self):
        self.assertAlmostEqual(distance([0, 2], [1]), 1)
        self.assertAlmostEqual(distance([0, 2], [0, 0, 2, 2]), 0)
