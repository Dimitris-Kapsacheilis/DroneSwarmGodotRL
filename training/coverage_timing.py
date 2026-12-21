"""Coverage timing from world-level discovery counts, sampled after each tick."""

class CoverageTiming:
    def __init__(self):
        self.first = {n: None for n in (65, 80, 90, 95)}
        self.previous = None
        self.longest = 0
        self.streak = 0
        self.initial = None
        self.initial_tick = None
        self.final = None

    def observe(self, tick, visited, traversable):
        if traversable <= 0 or visited < 0:
            raise ValueError("Invalid coverage counts")
        if self.initial is None:
            self.initial = visited
            self.initial_tick = tick
        pct = 100 * visited / traversable
        for threshold in self.first:
            if self.first[threshold] is None and pct >= threshold:
                self.first[threshold] = tick
        if self.first[80] is not None and self.previous is not None:
            self.streak = self.streak + 1 if visited == self.previous else 0
            self.longest = max(self.longest, self.streak)
        self.previous = visited
        self.final = pct

    def result(self, ticks, seconds_per_tick):
        result = {f"first_{n}_tick": t for n, t in self.first.items()}
        for a, b in ((65, 80), (80, 95)):
            result[f"ticks_{a}_to_{b}"] = (
                self.first[b] - self.first[a]
                if self.first[a] is not None and self.first[b] is not None else None
            )
        result["longest_zero_discovery_after_80"] = self.longest if self.first[80] is not None else None
        result["new_voxels_per_second"] = (
            (self.previous - self.initial) / ((ticks - self.initial_tick) * seconds_per_tick)
            if self.initial is not None and ticks > self.initial_tick and seconds_per_tick > 0 else None
        )
        return result
