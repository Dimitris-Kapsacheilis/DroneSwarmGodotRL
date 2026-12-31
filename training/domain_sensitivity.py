"""Run paired domain sensitivity evaluations with a fixed checkpoint and seeds."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import re
import subprocess
import sys
from pathlib import Path
from statistics import mean

SOURCES = ("localization", "sensing", "communications", "motion", "wind", "map", "battery")
METRICS = ("coverage_pct", "is_success", "hit_obstacle", "hit_teammate",
           "rejected_moves", "episode_timesteps", "battery_depleted")


def load_profiles(path):
    profiles = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(profiles, list) or not profiles:
        raise ValueError("Profiles must be a nonempty list")
    names = set()
    for profile in profiles:
        name = profile["name"]
        severity = profile["severity"]
        sources = profile.get("sources", list(SOURCES))
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name) or name in names:
            raise ValueError("Profile names must be unique identifiers")
        if isinstance(severity, bool) or not isinstance(severity, (int, float)) or not 0 <= severity <= 1.5:
            raise ValueError("Severity must be between 0 and 1.5")
        if not isinstance(sources, list) or not sources or len(set(sources)) != len(sources) or not set(sources) <= set(SOURCES):
            raise ValueError("Invalid sources")
        names.add(name)
    if profiles[0]["severity"] != 0:
        raise ValueError("First profile must have zero severity for the paired reference")
    return profiles


def read_episodes(path):
    with path.open(encoding="utf-8", newline="") as file:
        rows = list(csv.DictReader(file))
    indexed = {}
    for row in rows:
        key = (row["scenario"], row["seed"], row["episode"])
        if key in indexed:
            raise ValueError("Duplicate episode key")
        indexed[key] = row
    if not indexed:
        raise ValueError("Empty evaluation")
    return indexed


def numeric(value):
    return float({"True": "1", "False": "0"}.get(value, value))


def write_comparison(output, profiles, runs):
    reference = runs[0]
    rows = []
    summary = []
    for profile, run in zip(profiles, runs):
        if run.keys() != reference.keys():
            raise ValueError("Episode keys differ from reference")
        differences = {metric: [] for metric in METRICS}
        paired = {metric: [] for metric in METRICS}
        for key in sorted(run):
            a, b = run[key], reference[key]
            same_layout = all(a.get(field, "") and a.get(field) == b.get(field)
                              for field in ("layout_hash", "start_state_hash"))
            row = dict(profile=profile["name"], scenario=key[0], seed=key[1], episode=key[2],
                       same_layout_and_start=bool(same_layout))
            for metric in METRICS:
                if metric in a and metric in b:
                    value = numeric(a[metric])
                    delta = value - numeric(b[metric])
                    row[metric] = value
                    row[metric + "_difference"] = delta
                    differences[metric].append(delta)
                    if same_layout:
                        paired[metric].append(delta)
            rows.append(row)
        summary.append({"profile": profile["name"], "episodes": len(run),
                        "matching_layouts_and_starts": sum(
                            all(run[k].get(f, "") and run[k].get(f) == reference[k].get(f)
                                for f in ("layout_hash", "start_state_hash")) for k in run),
                        "paired_mean_differences": {k: mean(v) for k, v in paired.items() if v},
                        "mean_differences": {k: mean(v) for k, v in differences.items() if v}})
    with (output / "paired_episodes.csv").open("w", newline="", encoding="utf-8") as file:
        fields = list(dict.fromkeys(k for row in rows for k in row))
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profiles", type=Path, default=Path(__file__).parent / "experiments/domain_sensitivity.json")
    parser.add_argument("--match_run", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--godot_path", required=True)
    parser.add_argument("--seeds", type=int, nargs="+", required=True)
    parser.add_argument("--episodes", type=int, default=1)
    parser.add_argument("--max_episode_timesteps", type=int, help="Override the episode limit for smoke checks.")
    parser.add_argument("--adjacent_safety", choices=("legacy", "shadow", "enforce", "estimated"),
                        help="Override the matched run safety mode for every profile")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--port", type=int, default=11008)
    args = parser.parse_args()
    profiles = load_profiles(args.profiles)
    if args.episodes < 1 or len(set(args.seeds)) != len(args.seeds):
        parser.error("Episodes must be positive and seeds unique")
    if args.adjacent_safety == "estimated" and any(
        "localization" not in p.get("sources", SOURCES) for p in profiles
    ):
        parser.error("Estimated safety requires localization in every profile")
    if not 1 <= args.workers <= 24 or args.port < 1024 or args.port + len(profiles) > 65536:
        parser.error("Use 1–24 workers and a valid port per profile")
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / ".gdignore").touch()
    def evaluate(item):
        index, profile = item
        cmd = [sys.executable, str(Path(__file__).with_name("evaluate.py")),
               "--port", str(args.port + index), "--godot_path", args.godot_path, "--match_run", str(args.match_run),
               "--model", str(args.model), "--scenarios", "forest", "--seeds", *map(str, args.seeds),
               "--episodes", str(args.episodes), "--domain_randomization", "--domain_clean_fraction", "0",
               "--domain_severity", str(profile["severity"]),
               "--domain_sources", ",".join(profile.get("sources", SOURCES))]
        if args.max_episode_timesteps is not None:
            if args.max_episode_timesteps < 1:
                parser.error("Episode limit must be positive")
            cmd.extend(["--max_episode_timesteps", str(args.max_episode_timesteps)])
        if args.adjacent_safety:
            cmd.extend(["--adjacent_safety", args.adjacent_safety])
        print("Evaluating", profile["name"], flush=True)
        result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        (args.output / (profile["name"] + ".log")).write_text(result.stdout, encoding="utf-8")
        if result.returncode:
            raise RuntimeError(f"Evaluation failed for {profile['name']}; see its log")
        match = re.search(r"Run directory: (.+)", result.stdout)
        if not match:
            raise RuntimeError("Evaluation did not report its run directory")
        directory = Path(match.group(1).strip())
        return read_episodes(directory / "episodes.csv"), {"profile": profile, "directory": str(directory), "command": cmd}

    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        runs, records = zip(*pool.map(evaluate, enumerate(profiles)))
    (args.output / "runs.json").write_text(json.dumps(records, indent=2) + "\n", encoding="utf-8")
    write_comparison(args.output, profiles, runs)


if __name__ == "__main__":
    main()
