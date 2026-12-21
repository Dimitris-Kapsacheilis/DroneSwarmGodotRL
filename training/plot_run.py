"""Plot episode metrics and optional per-tick evaluation rewards."""
import argparse
import csv
import json
from collections import defaultdict, deque
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def rolling_mean(values, window):
    """Trailing mean, using the available samples at the start."""
    recent = deque()
    total = 0.0
    result = []
    for value in values:
        recent.append(value)
        total += value
        if len(recent) > window:
            total -= recent.popleft()
        result.append(total / len(recent))
    return result


def plot(directory, smooth=1):
    if smooth < 1:
        raise ValueError("Smoothing window must be positive")
    directory = Path(directory)
    source = next((directory / name for name in ("episodes.csv", "swarm_episodes.csv")
                   if (directory / name).is_file()), None)
    if source:
        with source.open(encoding="utf-8-sig", newline="") as handle:
            rows = list(csv.DictReader(handle))
        fields = [("mean_drone_return", "Mean drone return"), ("coverage_pct", "Coverage (%)"),
                  ("mean_drone_distance", "Mean distance"), ("drone_distance", "Mean distance"),
                  ("hit_teammate", "Teammate collision"), ("episode_timesteps", "Episode ticks")]
        available = [(key, label) for key, label in fields if any(r.get(key) for r in rows)]
        if available:
            fig, axes = plt.subplots(len(available), 1, figsize=(10, 3 * len(available)), squeeze=False)
            for ax, (key, label) in zip(axes[:, 0], available):
                points = [(i + 1, float(r[key] == "True") if r[key] in ("True", "False") else float(r[key]))
                          for i, r in enumerate(rows) if r.get(key)]
                groups = defaultdict(list)
                for x, y in points:
                    groups[rows[x - 1].get("policy", "Training")].append((x, y))
                for label_name, series in groups.items():
                    xs, ys = zip(*series)
                    if smooth > 1:
                        ax.plot(xs, ys, linewidth=0.6, alpha=0.18)
                    ax.plot(xs, rolling_mean(ys, smooth), linewidth=1.4, label=label_name)
                if len(groups) > 1:
                    ax.legend()
                ax.set_ylabel(label)
                ax.grid(alpha=0.25)
            axes[-1, 0].set_xlabel("Completed episode")
            fig.tight_layout()
            name = "episode_metrics.png" if smooth == 1 else f"episode_metrics_smooth_{smooth}.png"
            fig.savefig(directory / name, dpi=140)
            plt.close(fig)
    reward_csv = directory / "reward_ticks.csv"
    if reward_csv.is_file():
        series = defaultdict(dict)
        with reward_csv.open(encoding="utf-8", newline="") as handle:
            for row in csv.DictReader(handle):
                key = (row["policy"], row["seed"], row["episode"])
                tick = int(row["tick"])
                total, count = series[key].get(tick, (0.0, 0))
                series[key][tick] = (total + float(row["reward"]), count + 1)
        if series:
            fig, ax = plt.subplots(figsize=(10, 5))
            for (policy, seed, episode), values in series.items():
                running = 0.0
                xs, ys = [], []
                for tick, (total, count) in sorted(values.items()):
                    running += total / count
                    xs.append(tick)
                    ys.append(running)
                ax.plot(xs, ys, label=f"{Path(policy).name}, seed {seed}, ep {episode}")
            ax.set(xlabel="Sync tick", ylabel="Cumulative mean drone reward")
            ax.grid(alpha=0.25)
            if len(series) <= 12:
                ax.legend()
            fig.tight_layout()
            fig.savefig(directory / "reward_over_time.png", dpi=140)
            plt.close(fig)
    trace = directory / "trace.jsonl"
    if trace.is_file():
        totals = {}
        with trace.open(encoding="utf-8") as handle:
            for line in handle:
                row = json.loads(line)
                episode = row["episode"]
                values = totals.setdefault(episode, [])
                reward = row["reward"]
                previous = values[-1] if values else [0.0] * len(reward)
                values.append([a + b for a, b in zip(previous, reward)])
        if totals:
            fig, ax = plt.subplots(figsize=(10, 5))
            for episode, values in totals.items():
                ax.plot([sum(v) / len(v) for v in values], label=f"Episode {episode}")
            ax.set(xlabel="Sync tick", ylabel="Cumulative mean drone reward")
            ax.grid(alpha=0.25)
            ax.legend()
            fig.tight_layout()
            fig.savefig(directory / "reward_over_time.png", dpi=140)
            plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--smooth", type=int, default=1, help="Trailing average window in episodes (default: 1, raw)")
    args = parser.parse_args()
    if args.smooth < 1:
        parser.error("--smooth must be positive")
    plot(args.directory, smooth=args.smooth)
