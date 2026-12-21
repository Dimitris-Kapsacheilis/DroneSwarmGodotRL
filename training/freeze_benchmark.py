"""Select a checkpoint using complete selection trials and write a frozen manifest."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
from statistics import mean

from benchmark import paired_rows, validate_seed_splits


def truth(value):
    if value not in ("True", "False", "1", "0"):
        raise ValueError(f"Invalid boolean: {value}")
    return value in ("True", "1")


def select_checkpoint(manifest, rows):
    validate_seed_splits(manifest["selection_seeds"], manifest["final_seeds"])
    expected = {(scenario, seed, episode)
                for scenario in manifest["scenarios"] for seed in manifest["selection_seeds"]
                for episode in range(1, manifest["episodes"] + 1)}
    groups = defaultdict(list)
    for row in rows:
        digest = row["checkpoint_sha256"]
        if digest:
            if row["inference"] != manifest["inference"]:
                raise ValueError("Mixed inference modes")
            groups[digest].append(dict(row, seed=int(row["seed"]), episode=int(row["episode"])))
    if not groups:
        raise ValueError("No checkpoint trials")
    reference = next(iter(groups.values()))
    ranking = []
    for digest, trials in groups.items():
        pairs = paired_rows(trials, reference)
        keys = {(r["scenario"], r["seed"], r["episode"]) for r, _ in pairs}
        if keys != expected:
            raise ValueError("Incomplete or unexpected selection trials")
        decisions = {int(r["checkpoint_decisions"]) for r in trials}
        if len(decisions) != 1:
            raise ValueError("Inconsistent checkpoint decision count")
        standard = [r for r in trials if r["scenario"] == "standard"]
        if not standard:
            raise ValueError("Selection requires the standard scenario")
        metric = "patrol_window_heat_pct" if manifest["mission"] == "patrol" else "is_success"
        scores = defaultdict(list)
        for row in standard:
            scores[row["seed"]].append(float(row[metric]) if metric != "is_success" else truth(row[metric]))
        failures = sum(not truth(r["time_limit"] if manifest["mission"] == "patrol" else r["is_success"])
                       for r in standard)
        ranking.append((-mean(mean(v) for v in scores.values()), failures, decisions.pop(), digest))
    return min(ranking)[-1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--episodes", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--reviewed-final-seed-history", action="store_true", required=True)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    if manifest["version"] != 1 or manifest["status"] != "draft":
        parser.error("Expected a draft version 1 manifest")
    with args.episodes.open(encoding="utf-8", newline="") as stream:
        digest = select_checkpoint(manifest, list(csv.DictReader(stream)))
    manifest.update(status="frozen", selected_checkpoint_sha256=digest, final_seed_history_reviewed=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(manifest, stream, indent=2)
        stream.write("\n")
    print(f"Frozen checkpoint {digest} in {args.output}")


if __name__ == "__main__":
    main()
