"""Keyed paired-trial validation and seed-level comparison statistics."""
from collections import defaultdict
from math import sqrt
from statistics import mean, stdev
import json
from pathlib import Path

from contracts import sha256_file


def validate_seed_splits(selection, final):
    if len(set(selection)) != len(selection) or len(set(final)) != len(final):
        raise ValueError("Duplicate seeds within a split")
    if set(selection) & set(final):
        raise ValueError("Selection and final seeds overlap")


def apply_manifest(args):
    if not args.manifest:
        if args.split:
            raise ValueError("--split requires --manifest")
        return None
    if args.split not in ("selection", "final"):
        raise ValueError("--manifest requires --split selection or final")
    manifest = json.loads(Path(args.manifest).read_text(encoding="utf-8"))
    if manifest.get("version") != 1:
        raise ValueError("Unsupported experiment manifest version")
    validate_seed_splits(manifest["selection_seeds"], manifest["final_seeds"])
    if manifest["inference"] not in ("deterministic", "sampled"):
        raise ValueError("Unsupported inference mode")
    options = {key: manifest[key] for key in ("mission", "scenarios", "episodes", "max_episode_timesteps",
                                               "action_repeat", "speedup", "nfz_training", "action_mode",
                                               "mpc_prediction_horizon", "mpc_execution_steps", "macro_actions")}
    options["seeds"] = manifest[f"{args.split}_seeds"]
    for key, value in options.items():
        supplied = getattr(args, key)
        if supplied is not None and supplied != value:
            raise ValueError(f"--{key} conflicts with the manifest")
        setattr(args, key, value)
    if args.stochastic and manifest["inference"] != "sampled":
        raise ValueError("--stochastic conflicts with the manifest")
    args.stochastic = manifest["inference"] == "sampled"
    if args.legacy_contract:
        raise ValueError("Unverified legacy checkpoints cannot be used in a manifest benchmark")
    if args.split == "final":
        if manifest.get("status") != "frozen" or not manifest.get("final_seed_history_reviewed"):
            raise ValueError("Final evaluation requires a frozen manifest and reviewed seed history")
        models = args.model or []
        if len(models) != 1 or sha256_file(models[0]) != manifest.get("selected_checkpoint_sha256"):
            raise ValueError("Final evaluation requires the frozen selected checkpoint")
    return manifest


def index_episodes(rows):
    indexed = {}
    for row in rows:
        key = (row["scenario"], row["seed"], row["episode"])
        if key in indexed:
            raise ValueError(f"Duplicate trial: {key}")
        if not row.get("layout_hash") or not row.get("start_state_hash"):
            raise ValueError(f"Unverified trial: {key}")
        indexed[key] = row
    return indexed


def paired_rows(rows, reference):
    left, right = index_episodes(rows), index_episodes(reference)
    if left.keys() != right.keys():
        raise ValueError("Trial keys differ")
    pairs = []
    for key in sorted(left):
        a, b = left[key], right[key]
        for field in ("layout_hash", "start_state_hash"):
            if a[field] != b[field]:
                raise ValueError(f"{field} differs for {key}")
        pairs.append((a, b))
    return pairs


def paired_statistics(rows, reference, metric, tolerance=1e-6):
    pairs = paired_rows(rows, reference)
    if not pairs:
        raise ValueError("No paired trials")
    by_seed = defaultdict(list)
    for a, b in pairs:
        by_seed[a["seed"]].append(a[metric] - b[metric])
    differences = [mean(values) for values in by_seed.values()]
    return {
        "mean_difference": mean(differences),
        "standard_error": stdev(differences) / sqrt(len(differences)) if len(differences) > 1 else None,
        "wins": sum(d > tolerance for d in differences),
        "ties": sum(abs(d) <= tolerance for d in differences),
        "losses": sum(d < -tolerance for d in differences),
        "seeds": len(differences),
    }


def comparison_pairs(trials, totals, scenario):
    references = [item for item in trials if item[0] in ("idle", "random", "sweep", "boustrophedon", "heuristic", "reference")]
    checkpoints = [item for item in trials if item not in references]
    checkpoints.sort(key=lambda item: totals[scenario, item[1]][0].get("checkpoint_decisions", 0))
    pairs = [(candidate, reference) for candidate in checkpoints for reference in references]
    if checkpoints:
        pairs.extend((candidate, checkpoints[0]) for candidate in checkpoints[1:])
    return pairs


def coverage_report(totals, trials):
    lines = ["# Coverage comparison", "",
             "Success rate includes all trials. Time to success includes successful trials only.", ""]
    for scenario in dict.fromkeys(scenario for scenario, _ in totals):
        lines += [f"## {scenario}", "", "| Policy | Success | Time to success | Final coverage |",
                  "|---|---:|---:|---:|"]
        for label, key in trials:
            rows = totals[scenario, key]
            successful = [r for r in rows if r["is_success"]]
            seconds = f"{mean(r['simulated_seconds'] for r in successful):.2f} s" if successful else "—"
            lines.append(f"| {label} | {100 * len(successful) / len(rows):.2f}% | {seconds} | "
                         f"{mean(r['coverage_pct'] for r in rows):.2f}% |")
        for (label, key), (ref_label, ref_key) in comparison_pairs(trials, totals, scenario):
            stats = paired_statistics(totals[scenario, key], totals[scenario, ref_key], "is_success")
            lines.append(f"\n- {label} vs {ref_label}: {100 * stats['mean_difference']:+.2f} pp success; "
                         f"{stats['wins']}/{stats['ties']}/{stats['losses']} seed wins/ties/losses.")
            pairs = paired_rows(totals[scenario, key], totals[scenario, ref_key])
            completed = [(a, b) for a, b in pairs if a["is_success"] and b["is_success"]]
            delta = f"{mean(a['simulated_seconds'] - b['simulated_seconds'] for a, b in completed):+.2f} s" if completed else "unavailable"
            lines.append(f"  Paired completion difference {delta} ({len(completed)}/{len(pairs)} pairs).")
        lines.append("")
    return "\n".join(lines) + "\n"
