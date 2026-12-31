"""Fit synchronized empirical row distributions and evaluate held-out parameter traces."""
import argparse
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

from domain_profile import FIELDS, validate_profile


def read_trace(path, fields):
    if not fields or len(set(fields)) != len(fields) or any(f not in FIELDS for f in fields):
        raise ValueError("Select unique supported fields")
    groups = {}
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if not set(["timestamp", "vehicle_id", *fields]).issubset(reader.fieldnames or []):
            raise ValueError("Missing trace columns")
        for row in reader:
            timestamp = float(row["timestamp"])
            vehicle = row["vehicle_id"].strip()
            if not math.isfinite(timestamp) or not vehicle:
                raise ValueError("Invalid timestamp or vehicle ID")
            group = groups.setdefault(timestamp, {})
            if vehicle in group:
                raise ValueError("Duplicate timestamp and vehicle")
            values = {}
            for field in fields:
                value = float(row[field])
                unit, low, high = FIELDS[field]
                if not math.isfinite(value) or not low <= value <= high or (unit == "ticks" and not value.is_integer()):
                    raise ValueError(f"Invalid {field}")
                values[field] = int(value) if unit == "ticks" else value
            group[vehicle] = values
    if not groups:
        raise ValueError("Empty trace")
    ids = sorted(next(iter(groups.values())))
    if len(ids) < 3 or any(sorted(g) != ids for g in groups.values()):
        raise ValueError("Every timestamp must contain the same three or more vehicles")
    return ids, [{"vehicles": [g[v] for v in ids]} for _, g in sorted(groups.items())]


def correlation(xs, ys):
    mx, my = statistics.mean(xs), statistics.mean(ys)
    xx = sum((x-mx)**2 for x in xs)
    yy = sum((y-my)**2 for y in ys)
    return sum((x-mx)*(y-my) for x, y in zip(xs, ys)) / math.sqrt(xx*yy) if xx and yy else None


def columns(rows, fields):
    return {f: [v[f] for row in rows for v in row["vehicles"]] for f in fields}


def fit(calibration, validation, fields, metadata, output):
    if Path(calibration).read_bytes() == Path(validation).read_bytes():
        raise ValueError("Calibration and validation traces must differ")
    ids, rows = read_trace(calibration, fields)
    if read_trace(validation, fields)[0] != ids:
        raise ValueError("Calibration and validation vehicle IDs differ")
    profile = dict(schema=1, **metadata, parameters={
        f: dict(unit=FIELDS[f][0], distribution="empirical synchronized rows",
                reference_frame=metadata["reference_frame"], cadence=metadata["cadence"],
                correlations="joint row sampling", validity=metadata["valid_from"] + "/" + metadata["valid_until"])
        for f in fields}, rows=rows)
    profile["vehicle_ids"] = ids
    profile["trace_sha256"] = {name: hashlib.sha256(Path(p).read_bytes()).hexdigest()
                               for name, p in (("calibration", calibration), ("validation", validation))}
    if Path(output).exists():
        raise FileExistsError(output)
    Path(output).write_text(json.dumps(profile, indent=2, allow_nan=False), encoding="utf-8")
    validate_profile(output)


def distance(a, b):
    # Exact empirical one-dimensional Wasserstein distance for unequal sample counts.
    a, b = sorted(a), sorted(b)
    i = j = 0
    position = total = 0.0
    while i < len(a) and j < len(b):
        end = min((i+1)/len(a), (j+1)/len(b))
        total += (end-position) * abs(a[i]-b[j])
        position = end
        if (i+1)/len(a) <= end:
            i += 1
        if (j+1)/len(b) <= end:
            j += 1
    return total


def evaluate(profile_path, trace):
    validate_profile(profile_path)
    profile = json.loads(Path(profile_path).read_text(encoding="utf-8"))
    digest = hashlib.sha256(Path(trace).read_bytes()).hexdigest()
    if digest == profile.get("trace_sha256", {}).get("calibration"):
        raise ValueError("Cannot validate on calibration trace")
    fields = list(profile["parameters"])
    ids, rows = read_trace(trace, fields)
    if ids != profile.get("vehicle_ids", ids):
        raise ValueError("Fleet IDs differ")
    if len(ids) != len(profile["rows"][0]["vehicles"]):
        raise ValueError("Fleet size differs")
    a, b = columns(profile["rows"], fields), columns(rows, fields)
    bounds = {f: (min(a[f]), max(a[f])) for f in fields}
    metrics = {f: dict(fit_mean=statistics.mean(a[f]), holdout_mean=statistics.mean(b[f]),
                       wasserstein=distance(a[f], b[f]),
                       outside_fit_range=sum(x < bounds[f][0] or x > bounds[f][1] for x in b[f])/len(b[f]))
               for f in fields}
    correlations = {}
    for i, f in enumerate(fields):
        for g in fields[i+1:]:
            correlations[f + ":" + g] = dict(fit=correlation(a[f], a[g]), holdout=correlation(b[f], b[g]))
    return dict(holdout_matches_declared_hash=digest == profile.get("trace_sha256", {}).get("validation"),
                holdout_timestamps=len(rows), fleet_size=len(ids), metrics=metrics, correlations=correlations)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("fit")
    for arg in ("calibration", "validation", "output"):
        p.add_argument(arg, type=Path)
    p.add_argument("--fields", required=True, help="Comma-separated supported parameter names")
    p.add_argument("--metadata", required=True, type=Path, help="JSON profile metadata")
    p = sub.add_parser("evaluate")
    p.add_argument("profile", type=Path)
    p.add_argument("trace", type=Path)
    args = parser.parse_args()
    if args.command == "fit":
        metadata = json.loads(args.metadata.read_text(encoding="utf-8"))
        fit(args.calibration, args.validation, args.fields.split(","), metadata, args.output)
    else:
        print(json.dumps(evaluate(args.profile, args.trace), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
