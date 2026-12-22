"""A 3D boustrophedon reference for the adjacent26 coverage simulator."""
import heapq
import math
from itertools import combinations, product

import numpy as np


def adjacent_offsets():
    axes = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1), (0, 0, 0)]
    diagonals = []
    for pair in ((0, 1), (0, 2), (1, 2)):
        for signs in product((1, -1), repeat=2):
            v = [0, 0, 0]
            for axis, sign in zip(pair, signs):
                v[axis] = sign
            diagonals.append(tuple(v))
    return np.array(axes + diagonals + list(product((1, -1), repeat=3)), dtype=int)


OFFSETS = adjacent_offsets()
MOVES = []
for offset in OFFSETS:
    delta = tuple(map(int, offset))
    if not any(delta):
        continue
    axes = [i for i, value in enumerate(delta) if value]
    intermediate = tuple(tuple(delta[i] if i in subset else 0 for i in range(3))
                         for size in range(1, len(axes)) for subset in combinations(axes, size))
    MOVES.append((delta, intermediate, math.sqrt(sum(v*v for v in delta))))


def sweep_targets(grid, drones, spacing):
    """Partition Z lanes among drones and alternate X sweeps across Y layers."""
    nx, ny, nz = map(int, grid)
    centers = lambda n: list(range(min(spacing // 2, n - 1), n, spacing))
    lanes = centers(nz)
    result = []
    for drone in range(drones):
        rows = [z for i, z in enumerate(lanes) if i % drones == drone]
        targets = []
        for layer, y in enumerate(centers(ny)):
            for row, z in enumerate(rows if layer % 2 == 0 else rows[::-1]):
                forward = (layer * len(rows) + row) % 2 == 0
                targets.append((0 if forward else nx - 1, y, z))
                targets.append((nx - 1 if forward else 0, y, z))
        result.append(targets)
    return result


class BoustrophedonCoverage:
    def __init__(self, settings, drones):
        if settings.get("mission") != "coverage" or settings.get("action_mode") != "adjacent26":
            raise ValueError("Boustrophedon requires coverage with adjacent26 actions")
        self.grid = np.asarray(settings["grid_size"], dtype=int)
        self.frontier_count = int(settings.get("max_tracked_frontiers", 3))
        self.distance_scale = settings.get("observation_distance_scale", 30) / settings.get("cell_size", 1)
        self.peer_offset = settings.get("peer_state_offset", 50)
        self.peer_capacity = settings.get("peer_capacity", 3)
        # A spherical footprint must cover the gaps between four neighboring lanes.
        spacing = max(1, int(settings.get("sensor_radius", 3) * np.sqrt(2)))
        self.targets = sweep_targets(self.grid, drones, spacing)
        self.drones = drones
        self.reset()

    def reset(self):
        self.index = [0] * self.drones
        self.visits = [dict() for _ in range(self.drones)]
        self.best_distance = [float('inf')] * self.drones
        self.stale = [0] * self.drones
        self.cleanup_target = [None] * self.drones
        self.cleanup_age = [0] * self.drones
        self.blocked = [set() for _ in range(self.drones)]
        self.paths = [[] for _ in range(self.drones)]
        self.path_targets = [None] * self.drones

    def observe_obstacles(self, drone, position, mask):
        blocked = self.blocked[drone]
        for i in range(6):
            cell = position + OFFSETS[i]
            if not mask[i] and np.all(cell >= 0) and np.all(cell < self.grid):
                blocked.add(tuple(cell))
        blocked.discard(tuple(position))

    def next_cell(self, drone, cell, target, neighbors):
        """Replan around observed obstacles, assuming unknown cells are clear."""
        path = self.paths[drone]
        if self.path_targets[drone] == target and path and path[0] == cell:
            path.pop(0)
        if self.path_targets[drone] == target and path and path[0] in neighbors:
            return path[0]
        self.path_targets[drone] = target
        blocked = self.blocked[drone]
        distance = math.dist
        queue = [(distance(cell, target), 0.0, cell)]
        costs, parents = {cell: 0.0}, {}
        best = cell
        while queue and len(costs) < 4000:
            _, cost, current = heapq.heappop(queue)
            if cost > costs[current]:
                continue
            if distance(current, target) < distance(best, target):
                best = current
            if current == target or (target in blocked and distance(current, target) <= 1):
                best = current
                break
            for offset, intermediate, length in MOVES:
                nxt = (current[0] + offset[0], current[1] + offset[1], current[2] + offset[2])
                if current == cell and nxt not in neighbors:
                    continue
                if nxt in blocked or any(nxt[j] < 0 or nxt[j] >= self.grid[j] for j in range(3)):
                    continue
                if any((current[0] + d[0], current[1] + d[1], current[2] + d[2]) in blocked for d in intermediate):
                    continue
                new_cost = cost + length
                if new_cost < costs.get(nxt, float('inf')):
                    costs[nxt] = new_cost
                    parents[nxt] = current
                    heapq.heappush(queue, (new_cost + distance(nxt, target), new_cost, nxt))
        route = []
        while best != cell:
            route.append(best)
            best = parents[best]
        self.paths[drone] = route[::-1]
        return self.paths[drone][0] if route else min(neighbors, key=lambda n: (distance(n, target), n))

    def resume_near(self, obs):
        """Join a sweep lane near the current position when taking over a scene."""
        self.reset()
        positions = np.floor(obs['obs'][:, :3] * self.grid).astype(int).clip(0, self.grid - 1)
        for drone, position in enumerate(positions):
            targets = self.targets[drone]
            if not targets:
                continue
            # Each endpoint terminates an X sweep. Measure distance to the whole
            # lane so switching in its middle does not jump to another layer.
            def lane_distance(i):
                end = np.asarray(targets[i])
                nearest = np.array([position[0], end[1], end[2]])
                distance = int(np.sum((position - nearest) ** 2))
                direction = 1 if end[0] == self.grid[0] - 1 else -1
                velocity = float(obs['obs'][drone, 3])
                return distance, -(direction * velocity), i
            self.index[drone] = min(range(1, len(targets), 2), key=lane_distance)

    def cleanup(self, drone, cell, position, state, neighbors):
        # Frontier vectors start at observation index 8. Padding is [1, 1, 1].
        count = self.frontier_count
        vectors = state[8:8 + 3 * count].reshape(-1, 3)
        candidates = [tuple(np.clip(np.rint(position + v * self.distance_scale), 0, self.grid - 1).astype(int))
                      for v in vectors if not np.allclose(v, 1) and np.linalg.norm(v) > 0.001]
        candidates = [p for p in candidates if p != cell]
        reserved = {target for i, target in enumerate(self.cleanup_target) if i != drone and target is not None}
        target = self.cleanup_target[drone]
        self.cleanup_age[drone] += 1
        if target is None or target == cell or (candidates and target not in candidates) or self.cleanup_age[drone] > 120:
            if not candidates:
                # Search unvisited cells in this drone's part of the grid.
                candidates = [p for p in product(*(range(int(n)) for n in self.grid))
                              if p[2] % self.drones == drone and p not in self.visits[drone]]
            if not candidates:
                candidates = neighbors
            target = min(candidates, key=lambda p: (
                sum((a-b)**2 for a, b in zip(cell, p)) + 25 * (p in reserved)
                + 10 * self.visits[drone].get(p, 0), p)) if candidates else cell
            self.cleanup_target[drone] = target
            self.cleanup_age[drone] = 0
        return self.next_cell(drone, cell, target, neighbors) if neighbors else cell

    def actions(self, obs, ready, space):
        states = obs["obs"]
        positions = np.floor(states[:, :3] * self.grid).astype(int).clip(0, self.grid - 1)
        actions = np.full((len(states), *space.shape), 6, dtype=space.dtype)
        for drone, position in enumerate(positions):
            if ready is not None and not ready[drone]:
                continue
            cell = tuple(position)
            mask = states[drone, -27:] > 0.5
            self.observe_obstacles(drone, position, mask)
            neighbors = [tuple(position + v) for i, v in enumerate(OFFSETS)
                         if i != 6 and mask[i] and np.all(position + v >= 0) and np.all(position + v < self.grid)]
            peers = states[drone, self.peer_offset:self.peer_offset + 8 * self.peer_capacity].reshape(-1, 8)[:, :3]
            relative = [v * self.distance_scale for v in peers if not np.allclose(v, 1)]
            neighbors = [n for n in neighbors if all(
                np.linalg.norm(np.asarray(n) - position - peer) >= min(1.5, np.linalg.norm(peer) + 0.1)
                for peer in relative)]
            self.visits[drone][cell] = self.visits[drone].get(cell, 0) + 1
            targets = self.targets[drone]
            while self.index[drone] < len(targets) and (cell == targets[self.index[drone]] or
                    (targets[self.index[drone]] in self.blocked[drone] and
                     math.dist(cell, targets[self.index[drone]]) <= 1)):
                self.index[drone] += 1
                self.best_distance[drone] = float('inf')
                self.stale[drone] = 0
            if not neighbors:
                continue
            if self.index[drone] >= len(targets):
                first = self.cleanup(drone, cell, position, states[drone], neighbors)
                delta = np.asarray(first) - position
                action = np.flatnonzero(np.all(OFFSETS == delta, axis=1))
                if len(action):
                    actions[drone] = int(action[0])
                continue
            target = targets[self.index[drone]]
            remaining = sum((a-b)**2 for a, b in zip(cell, target))
            if remaining < self.best_distance[drone]:
                self.best_distance[drone] = remaining
                self.stale[drone] = 0
            else:
                self.stale[drone] += 1
            if self.stale[drone] >= 60:
                self.index[drone] += 1
                self.best_distance[drone] = float('inf')
                self.stale[drone] = 0
                continue
            first = self.next_cell(drone, cell, target, neighbors)
            delta = np.asarray(first) - position
            action = np.flatnonzero(np.all(OFFSETS == delta, axis=1))
            if len(action):
                actions[drone] = int(action[0])
        return actions
