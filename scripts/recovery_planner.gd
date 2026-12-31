extends RefCounted

# A recovery route may use only free cells delivered to the map. This planner
# intentionally avoids simulator occupancy and returns no route when unknown.
const OFFSETS := [Vector3i.RIGHT, Vector3i.LEFT, Vector3i.UP, Vector3i.DOWN, Vector3i.FORWARD, Vector3i.BACK]

static func route(start: Vector3i, goal: Vector3i, observed_free: Dictionary, size: Vector3i) -> Array:
	if start == goal:
		return [start]
	if not observed_free.has(start) or not observed_free.has(goal):
		return []
	var queue: Array = [start]
	var previous := {start: start}
	var head := 0
	while head < queue.size():
		var current: Vector3i = queue[head]
		head += 1
		for offset: Vector3i in OFFSETS:
			var next := current + offset
			if next.x < 0 or next.y < 0 or next.z < 0 or next.x >= size.x or next.y >= size.y or next.z >= size.z:
				continue
			if previous.has(next) or not observed_free.has(next):
				continue
			previous[next] = current
			if next == goal:
				var result: Array = [goal]
				while result[0] != start:
					result.push_front(previous[result[0]])
				return result
			queue.append(next)
	return []

# Return a route to a reachable observed cell closer to the goal when the
# full route is still unknown. The caller can scan again after moving.
static func approach(start: Vector3i, goal: Vector3i, observed_free: Dictionary, size: Vector3i) -> Array:
	if not observed_free.has(start):
		return []
	var queue: Array = [start]
	var previous := {start: start}
	var best := start
	var head := 0
	while head < queue.size():
		var current: Vector3i = queue[head]
		head += 1
		if current.distance_squared_to(goal) < best.distance_squared_to(goal):
			best = current
		for offset: Vector3i in OFFSETS:
			var next := current + offset
			if next.x < 0 or next.y < 0 or next.z < 0 or next.x >= size.x or next.y >= size.y or next.z >= size.z:
				continue
			if previous.has(next) or not observed_free.has(next):
				continue
			previous[next] = current
			queue.append(next)
	if best == start:
		return []
	var result: Array = [best]
	while result[0] != start:
		result.push_front(previous[result[0]])
	return result
