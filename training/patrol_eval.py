"""Observation-only survey reference and fixed-window patrol scoring."""

from collections import deque
from statistics import mean

import numpy as np


AXES = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]])


class ScriptedSweep:
    def __init__(self, settings, num_drones, rng):
        self.settings = settings
        self.rng = rng
        self.grid = np.asarray(settings["grid_size"])
        self.offset = settings.get("directional_obs_offset")
        self.bounded = settings.get("action_mode") == "bounded_routes"
        if self.offset is None or settings.get("action_mode") not in {"bounded_routes", "discrete"}:
            raise ValueError("The sweep reference needs a current Godot build and bounded_routes or discrete actions.")
        self.num_drones = num_drones
        self.reset()

    def reset(self):
        self.history = [deque(maxlen=12) for _ in range(self.num_drones)]
        self.previous = np.full(self.num_drones, -1)

    def actions(self, obs, ready, space):
        states = obs["obs"]
        result = np.full((len(states), *space.shape), 6, dtype=space.dtype)
        positions = np.floor(states[:, :3] * self.grid).astype(int).clip(0, self.grid - 1)
        claimed = set()
        for drone in self.rng.permutation(len(states)):
            if ready is not None and not ready[drone]:
                continue
            directions = states[drone, self.offset:self.offset + 21].reshape(3, 7)[:, :6]
            static, clearance, cold = directions
            if self.bounded:
                stride = self.settings["route_stride_cells"]
                offsets = np.rint(states[drone, -57:].reshape(19, 3)[:6] * stride).astype(int)
            else:
                offsets = AXES * self.settings["discrete_step_cells"]
            candidates = []
            for action, offset in enumerate(offsets):
                target_cell = positions[drone] + offset
                target = tuple(target_cell)
                if (static[action] < 0 or clearance[action] < 0 or not offset.any() or target in claimed
                        or np.any(target_cell < 0) or np.any(target_cell >= self.grid)):
                    continue
                score = (0.65 * cold[action] + 0.3 * clearance[action]
                         + 0.25 * (action == self.previous[drone]) - 0.35 * self.history[drone].count(target)
                         - 0.1 * (action in (2, 3)) + self.rng.uniform(0, 0.12))
                candidates.append((score, action, target))
            if candidates:
                _, action, target = max(candidates)
                result[drone] = action
                self.previous[drone] = action
                self.history[drone].append(target)
                claimed.add(target)
        return result


def fixed_window_scores(metrics, episode_cap):
    duration_fraction = min(1.0, max(0.0, metrics["episode_timesteps"] / episode_cap))
    return {
        "patrol_window_heat_pct": metrics["patrol_mean_heat_pct"] * duration_fraction,
        "patrol_window_cold_pct": 100.0 - (100.0 - metrics["patrol_mean_cold_pct"]) * duration_fraction,
    }


def patrol_report(totals, trials, seeds, trial_seconds, revisit_seconds):
    lines = ["# Patrol comparison", "",
             f"Seeds: {', '.join(map(str, seeds))}. Each trial allows {trial_seconds:.1f} simulated seconds; "
             f"qualifying revisits require {revisit_seconds:g} seconds without a meaningful scan.", "",
             "Time after a failure counts as zero heat and 100% cold. Higher heat and revisited are better; "
             "lower cold is better. Compare completions before attributing differences to stronger patrolling.", ""]
    for scenario in dict.fromkeys(scenario for scenario, _ in totals):
        lines += [f"## {scenario}", "", "| Policy | Completed | Window heat | Window cold | Ever scanned | Revisited | NFZ / obstacle / team hits |",
                  "|---|---:|---:|---:|---:|---:|---:|"]
        policies = []
        for label, key in trials:
            rows = totals[scenario, key]
            policies.append((label, rows))
            values = [mean(row[key] for row in rows) for key in (
                "patrol_window_heat_pct", "patrol_window_cold_pct", "coverage_pct", "patrol_revisited_pct")]
            hits = " / ".join(str(sum(bool(row[key]) for row in rows))
                              for key in ("hit_nfz", "hit_obstacle", "hit_teammate"))
            lines.append(f"| {label} | {sum(row['time_limit'] for row in rows)}/{len(rows)} | " +
                         " | ".join(f"{value:.2f}%" for value in values) + f" | {hits} |")
        lines.append("")
        if len(policies) > 1:
            reference = next((item for item in policies if item[0] == "sweep"), policies[-1])
            comparisons = [(label, rows, *reference) for label, rows in policies if label != reference[0]]
            checkpoints = [item for item in policies if item[0].startswith("PPO ")]
            if len(checkpoints) > 1 and reference[0] != checkpoints[0][0]:
                comparisons.extend((*item, *checkpoints[0]) for item in checkpoints[1:])
            for label, rows, reference_label, reference_rows in comparisons:
                differences = [a["patrol_window_heat_pct"] - b["patrol_window_heat_pct"]
                               for a, b in zip(rows, reference_rows, strict=True)]
                wins = sum(delta > 1e-6 for delta in differences)
                revisit_delta = mean(a["patrol_revisited_pct"] - b["patrol_revisited_pct"]
                                     for a, b in zip(rows, reference_rows, strict=True))
                lines.append(f"- {label} vs {reference_label}: {mean(differences):+.2f} pp window heat; "
                             f"higher on {wins}/{len(differences)} paired trials; {revisit_delta:+.2f} pp revisited.")
            lines.append("")
    return "\n".join(lines) + "\n"
