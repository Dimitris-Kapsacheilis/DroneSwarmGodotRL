"""Summarize four serial adjacent26 evaluation CSVs with verified world pairing."""
import argparse
import csv
from statistics import mean


def load(path):
    with open(path, newline="", encoding="utf-8-sig") as handle:
        rows = list(csv.DictReader(handle))
    indexed = {(r["scenario"], int(r["seed"]), int(r["episode"])): r for r in rows}
    if not rows or len(indexed) != len(rows):
        raise ValueError(f"Empty or duplicate trials in {path}")
    return indexed


def summarize(paths):
    labels = ("legacy deterministic", "legacy sampled", "enforce deterministic", "enforce sampled")
    groups = dict(zip(labels, map(load, paths)))
    reference = groups[labels[0]]
    for label, rows in groups.items():
        if rows.keys() != reference.keys():
            raise ValueError(f"Trial keys differ for {label}")
        for key, row in rows.items():
            for field in ("layout_hash", "start_state_hash", "checkpoint_sha256"):
                if not row[field] or row[field] != reference[key][field]:
                    raise ValueError(f"{field} differs for {label} {key}")
    lines = ["# Adjacent26 paired pilot", "", "World and checkpoint hashes match for every pair.", "",
             "| Mode | Success | Mean coverage | Mean ticks to 95% (n) | Mean 80→95 ticks (n) | Denied / valid |",
             "|---|---:|---:|---:|---:|---:|"]
    def average(rows, field):
        vals = [float(r[field]) for r in rows if r.get(field, "") != ""]
        return f"{mean(vals):.1f} ({len(vals)})" if vals else "— (0)"
    for label, rows in groups.items():
        values = list(rows.values())
        success = sum(r["is_success"].lower() == "true" for r in values)
        denied = sum(int(float(r.get("joint_proposed_denials") or 0)) for r in values)
        valid = sum(int(float(r.get("joint_valid_requests") or 0)) for r in values)
        lines.append(f"| {label} | {success}/{len(values)} | {mean(float(r['coverage_pct']) for r in values):.2f}% | "
                     f"{average(values, 'first_95_tick')} | {average(values, 'ticks_80_to_95')} | "
                     f"{str(denied) + ' / ' + str(valid) if label.startswith('enforce') else '—'} |")
    lines += ["", "## Paired completion differences", ""]
    for a, b in ((labels[1], labels[0]), (labels[3], labels[2]), (labels[2], labels[0]), (labels[3], labels[1])):
        paired = [(groups[a][k], groups[b][k]) for k in reference
                  if all(groups[x][k]["is_success"].lower() == "true" for x in (a, b))]
        delta = mean(float(x["episode_timesteps"]) - float(y["episode_timesteps"]) for x, y in paired) if paired else None
        value = f"{delta:+.1f} ticks" if delta is not None else "unavailable"
        lines.append(f"- {a} minus {b} {value} ({len(paired)}/{len(reference)} pairs).")
    lines += ["", "Success rates include collisions and timeouts. Threshold durations use only reached thresholds."]
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", nargs=4, help="Legacy deterministic, legacy sampled, enforce deterministic, enforce sampled")
    print(summarize(parser.parse_args().csv), end="")
