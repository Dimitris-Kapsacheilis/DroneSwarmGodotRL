import json
import tempfile
import unittest
from pathlib import Path

from domain_profile import validate_profile


class ProfileValidationTests(unittest.TestCase):
    def test_synchronized_rows_and_bounds(self):
        profile = dict(schema=1, calibration_source="fit", validation_source="holdout",
                       valid_from="2026-01-01", valid_until="2027-01-01",
                       reference_frame="world", cadence="episode",
                       parameters={"initial_charge": dict(unit="ratio", distribution="empirical",
                           reference_frame="vehicle", cadence="episode",
                           correlations="synchronized", validity="declared")},
                       rows=[{"vehicles": [{"initial_charge": x} for x in (0.4, 0.6, 0.8)]}])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profile.json"
            path.write_text(json.dumps(profile), encoding="utf-8")
            self.assertEqual(len(validate_profile(path)), 64)
            profile["rows"][0]["vehicles"][0]["initial_charge"] = 1.1
            path.write_text(json.dumps(profile), encoding="utf-8")
            with self.assertRaises(ValueError):
                validate_profile(path)
