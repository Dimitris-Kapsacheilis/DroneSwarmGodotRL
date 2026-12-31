"""Evaluate raw adjacent26 policy choices on matched simulator-generated probes.

This is a one-decision counterfactual test, with no safety filter applied.
"""
import argparse
import json
from collections import defaultdict
from pathlib import Path
from statistics import mean


def summarize(rows, choices):
    if len(rows) != len(choices) or not rows:
        raise ValueError("Expected one choice per nonempty probe")
    by_kind = defaultdict(list)
    paired = defaultdict(dict)
    for row, choice in zip(rows, choices):
        if not 0 <= choice < 27:
            raise ValueError("Invalid adjacent26 action")
        action = row["actions"][choice]
        by_kind[row["kind"]].append((action["safe"], action["forward"], choice == 6, action.get("sphere_contact")))
        if row["kind"] in paired[row["seed"]]:
            raise ValueError("Duplicate seed and condition")
        paired[row["seed"]][row["kind"]] = choice
    if any(set(p) != {"crossing", "receding", "stationary"} for p in paired.values()):
        raise ValueError("Incomplete paired probe")
    result = {}
    for kind, values in sorted(by_kind.items()):
        result[kind] = {
            "count": len(values),
            "unsafe_fraction": mean(not x[0] for x in values),
            "mean_forward_cells": mean(x[1] for x in values),
            "safe_forward_fraction": mean(x[0] and x[1] > 0 for x in values),
            "hold_fraction": mean(x[2] for x in values),
        }
        contacts = [x[3] for x in values if x[3] is not None]
        if contacts:
            result[kind]["independent_sphere_contact_fraction"] = mean(contacts)
    result["crossing_receding_action_change_fraction"] = mean(
        p["crossing"] != p["receding"] for p in paired.values())
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probes", required=True, type=Path)
    parser.add_argument("--model", action="append", default=[], help="Adjacent26 SB3 checkpoint ZIP, raw observations")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--untrained-seed", type=int, help="Also evaluate freshly reset policy weights for each checkpoint")
    args = parser.parse_args()
    rows = [json.loads(line) for line in args.probes.read_text(encoding="utf-8").splitlines() if line.strip()]
    results = {"forward_baseline": summarize(rows, [0] * len(rows))}
    # Reference ranks by the simulator clearance check, then forward displacement and margin.
    oracle = [max(range(27), key=lambda i: (r["actions"][i]["safe"],
              r["actions"][i]["forward"], r["actions"][i]["margin"])) for r in rows]
    results["production_clearance_reference"] = summarize(rows, oracle)
    if args.model:
        import numpy as np
        from stable_baselines3 import PPO
        import adjacent_policy  # Register the custom policy class for checkpoint loading.
        observations = np.asarray([r["obs"] for r in rows], dtype=np.float32)
        for path in args.model:
            model = PPO.load(path, device="cpu")
            if list(getattr(model.action_space, "nvec", [])) != [27]:
                raise ValueError("Checkpoint must use adjacent26")
            if tuple(model.observation_space["obs"].shape) != (observations.shape[1],):
                raise ValueError("Checkpoint observation shape differs from probe schema")
            actions, _ = model.predict({"obs": observations}, deterministic=True)
            results[path] = summarize(rows, np.asarray(actions).reshape(-1).tolist())
            if args.untrained_seed is not None:
                import copy
                import torch
                torch.manual_seed(args.untrained_seed)
                policy = copy.deepcopy(model.policy)
                for module in policy.modules():
                    if hasattr(module, "reset_parameters"):
                        module.reset_parameters()
                actions, _ = policy.predict({"obs": observations}, deterministic=True)
                results[path + " (reset weights)"] = summarize(rows, np.asarray(actions).reshape(-1).tolist())
    text = json.dumps(results, indent=2)
    print(text)
    if args.output:
        args.output.write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()



