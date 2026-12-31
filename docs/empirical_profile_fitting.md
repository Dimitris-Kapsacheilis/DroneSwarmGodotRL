# Offline empirical profile fitting

The fitter consumes already derived, synchronized simulator parameters. It does not infer parameters from raw sensor or flight logs. Convert measured quantities into the units and bounds in [domain_profile.py](../training/domain_profile.py) using a separately validated conversion. No measured vehicle traces are included.

Provide separate calibration and holdout CSV files with a header such as:

```csv
timestamp,vehicle_id,initial_charge,link_delay
0,drone_a,0.82,2
0,drone_b,0.87,1
0,drone_c,0.91,3
```

These values are illustrative only. Use numeric timestamps in a consistent time unit and exactly matching timestamps for all vehicles in each snapshot. Every snapshot must contain the same set of at least three IDs. Tick fields must be integers. Parameter names are selected explicitly. The fitter retains synchronized rows as an empirical joint distribution, preserving within-row dependencies. It does not model temporal dynamics.

Create a metadata JSON file containing the strings `calibration_source`, `validation_source`, `valid_from`, `valid_until`, `reference_frame` and `cadence`. Use meaningful source identifiers and document the conversion and validity assumptions. Then run from the project root.

```powershell
python training/fit_domain_profile.py fit calibration.csv holdout.csv profile.json --fields initial_charge,link_delay --metadata metadata.json
python training/fit_domain_profile.py evaluate profile.json holdout.csv
```

The output includes source hashes, marginal means, one-dimensional Wasserstein distances, fractions outside the calibration range and pooled parameter correlations. Constant-variable correlations are null. Evaluation rejects the exact calibration file. The declared holdout hash match confirms file identity only. Establish independence by separating collection sessions and checking provenance. Identical samples can appear in differently encoded files. Review temporal behavior and cross-vehicle dependence independently. No automatic acceptance thresholds or physical safety guarantees are supplied.

The output profile is checked against the simulator schema. The profile is usable with the existing domain profile option after review. Keep raw logs and reports with the experiment records.
