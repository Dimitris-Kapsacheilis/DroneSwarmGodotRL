"""Offline review of simulation traces. This module has no hardware transport."""
import argparse
import json
import math
from pathlib import Path


def finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class TraceReview:
    def __init__(self, *, vehicle_ids, frame, max_age_seconds):
        if not vehicle_ids or len(set(vehicle_ids)) != len(vehicle_ids):
            raise ValueError("A unique reviewed roster is required")
        if not frame or not finite_number(max_age_seconds) or max_age_seconds <= 0:
            raise ValueError("A reviewed frame and positive freshness limit are required")
        self.ids = set(vehicle_ids)
        self.frame = frame
        self.max_age = max_age_seconds
        self.last_sequence = -1
        self.rejected = False

    def review(self, sample):
        reasons = []
        if not isinstance(sample, dict):
            reasons.append("invalid sample")
            sample = {}
        seq = sample.get("sequence")
        if type(seq) is not int or seq <= self.last_sequence:
            reasons.append("invalid or repeated sequence")
        else:
            self.last_sequence = seq
        now, stamp = sample.get("review_time"), sample.get("state_time")
        if not finite_number(now) or not finite_number(stamp) or not 0 <= now - stamp <= self.max_age:
            reasons.append("missing, future or stale telemetry")
        if sample.get("frame") != self.frame:
            reasons.append("invalid coordinate frame")
        if sample.get("link_ok") is not True:
            reasons.append("link unavailable")
        if sample.get("intervention") is not False:
            reasons.append("operator intervention or unknown status")
        rows = sample.get("vehicles")
        if not isinstance(rows, list) or not all(isinstance(row, dict) for row in rows):
            reasons.append("missing vehicle telemetry")
        else:
            ids = [row.get("id") for row in rows]
            if not all(isinstance(v, str) for v in ids) or len(set(ids)) != len(ids) or set(ids) != self.ids:
                reasons.append("conflicting or missing vehicle identities")
            for row in rows:
                position = row.get("position")
                if not isinstance(position, list) or len(position) != 3 or not all(map(finite_number, position)):
                    reasons.append("invalid position")
                if row.get("acknowledged") is not True:
                    reasons.append("missing acknowledgment")
        self.rejected |= bool(reasons)
        return {"sequence": seq, "disposition": "reject" if self.rejected else "review_required",
                "reasons": sorted(set(reasons))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--limits", type=Path, required=True)
    parser.add_argument("--trace", type=Path, required=True)
    args = parser.parse_args()
    review = TraceReview(**json.loads(args.limits.read_text(encoding="utf-8")))
    with args.trace.open(encoding="utf-8") as stream:
        for line in stream:
            print(json.dumps(review.review(json.loads(line))))


if __name__ == "__main__":
    main()
