"""Reports for the fixed, paired forest coverage benchmark."""
import csv
from statistics import mean

from benchmark import paired_rows, paired_statistics


def write_report(directory, suite, totals, trials):
    profiles = {p["seed"]: p for p in suite["profiles"]}
    reference = totals["forest", trials[0][1]]
    for _, key in trials:
        rows = totals["forest", key]
        if len(rows) != len(profiles) or {r["seed"] for r in rows} != set(profiles):
            raise ValueError("Forest suite is incomplete")
        paired_rows(rows, reference)
    ranked = sorted(trials, key=lambda t: (
        -mean(r["coverage_pct"] for r in totals["forest", t[1]]),
        sum(bool(r["hit_teammate"] or r["hit_obstacle"]) for r in totals["forest", t[1]]),
    ))
    lines = ["# Forest coverage benchmark", "",
             f"Ranked by mean final coverage across the same {len(profiles)} maps. Collision rate is the fraction of episodes with a collision.", "",
             "| Rank | Policy | Coverage | Success | Obstacle collision | Teammate collision | Mean drone return |",
             "|---:|---|---:|---:|---:|---:|---:|"]
    for rank, (label, key) in enumerate(ranked, 1):
        rows = totals["forest", key]
        pct = lambda field: 100 * mean(bool(r[field]) for r in rows)
        lines.append(f"| {rank} | {label} | {mean(r['coverage_pct'] for r in rows):.2f}% | "
                     f"{pct('is_success'):.2f}% | {pct('hit_obstacle'):.2f}% | "
                     f"{pct('hit_teammate'):.2f}% | {mean(r['mean_drone_return'] for r in rows):.2f} |")
    lines += ["", "## Paired coverage differences", ""]
    best_label, best_key = ranked[0]
    for label, key in ranked[1:]:
        stats = paired_statistics(totals["forest", best_key], totals["forest", key], "coverage_pct")
        lines.append(f"- {best_label} vs {label}: {stats['mean_difference']:+.2f} percentage points "
                     f"(SE {stats['standard_error'] or 0:.2f}; "
                     f"{stats['wins']}/{stats['ties']}/{stats['losses']} wins/ties/losses).")
    with (directory / "forest_profiles.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=["policy", "seed", "trees", "height", "width", "coverage_pct",
                                                 "is_success", "hit_obstacle", "hit_teammate", "mean_drone_return",
                                                 "layout_hash", "start_state_hash"])
        writer.writeheader()
        for label, key in ranked:
            for row in sorted(totals["forest", key], key=lambda r: r["seed"]):
                profile = profiles[row["seed"]]
                writer.writerow({"policy": label, **{k: profile[k] for k in ("seed", "trees", "height", "width")},
                                 **{k: row[k] for k in ("coverage_pct", "is_success", "hit_obstacle", "hit_teammate",
                                                         "mean_drone_return", "layout_hash", "start_state_hash")}})
    (directory / "forest_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
