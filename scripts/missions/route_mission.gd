extends RefCounted

## Simulation-only route and per-tick mission state.
var mode := ""
var valid := false
var succeeded := false
var failed := false
var tick := 0
var elapsed := 0.0
var frame := Vector3.ZERO
var velocity := Vector3.ZERO
var route_start := Vector3.ZERO
var route_end := Vector3.ZERO
var slots: Array[Vector3] = []
var credits: Array[float] = []
var observations: Array = []
var contact_time := 0.0
var loss := 0.0
var longest_loss := 0.0
var reacquisition_sum := 0.0
var reacquisitions := 0
var distance_error := 0.0
var distance_samples := 0
var dwell := 0.0
var shape_time := 0.0
var squared_error := 0.0
var worst_error := 0.0
var min_separation := INF
var last_seen: Array[Vector3] = []
var seen_age: Array[float] = []
var seen: Array[bool] = []

const ROUTE_LENGTH := 10
const FRAME_SPEED := 1.0
const SLOT_SPACING := 3.0
const BAND_MIN := 2.0
const BAND_MAX := 5.0
const LOSS_LIMIT := 12.0
const SLOT_TOLERANCE := 0.75
const MIN_SEPARATION := 1.0
const DWELL_SECONDS := 3.0
const WINDOW_SECONDS := 30.0

func settings() -> Dictionary:
	return {"version": 1, "route_length_cells": ROUTE_LENGTH, "frame_speed": FRAME_SPEED,
		"slot_spacing_cells": SLOT_SPACING, "band_min": BAND_MIN, "band_max": BAND_MAX,
		"loss_limit": LOSS_LIMIT, "slot_tolerance": SLOT_TOLERANCE,
		"min_separation": MIN_SEPARATION, "dwell_seconds": DWELL_SECONDS, "window_seconds": WINDOW_SECONDS}

func reset(mission: String, seed_value: int, grid: Node, drones: Array) -> bool:
	mode = mission
	valid = false
	succeeded = false
	failed = false
	tick = 0
	elapsed = 0.0
	contact_time = 0.0
	loss = 0.0
	longest_loss = 0.0
	reacquisition_sum = 0.0
	reacquisitions = 0
	distance_error = 0.0
	distance_samples = 0
	dwell = 0.0
	shape_time = 0.0
	squared_error = 0.0
	worst_error = 0.0
	min_separation = INF
	slots.clear()
	credits.clear()
	observations.clear()
	last_seen.clear()
	seen_age.clear()
	seen.clear()
	var rng := RandomNumberGenerator.new()
	rng.seed = seed_value
	var axes: Array[Vector3i] = [Vector3i.RIGHT, Vector3i.BACK]
	# Search a deterministic set of straight, traversable routes.
	for _attempt in range(500):
		var start := Vector3i(rng.randi_range(0, grid.grid_size.x - 1),
			rng.randi_range(1, maxi(1, grid.grid_size.y - 2)),
			rng.randi_range(0, grid.grid_size.z - 1))
		var axis: Vector3i = axes[rng.randi_range(0, 1)]
		var side := Vector3i(axis.z, 0, axis.x)
		var offsets: Array[Vector3] = []
		var feasible := true
		for i in range(drones.size() if mode == "formation" else 1):
			var offset_cells := roundi((float(i) - (drones.size() - 1) * 0.5) * SLOT_SPACING) if mode == "formation" else 0
			var first := start + side * offset_cells
			var last := first + axis * ROUTE_LENGTH
			if grid.trace_direct_cells(first, last).is_empty():
				feasible = false
				break
			offsets.append(Vector3(side * offset_cells) * grid.cell_size)
		if feasible:
			route_start = grid.grid_to_world(start)
			route_end = grid.grid_to_world(start + axis * ROUTE_LENGTH)
			frame = route_start
			velocity = Vector3(axis) * FRAME_SPEED
			slots = offsets
			valid = true
			break
	for _drone in drones:
		credits.append(0.0)
		observations.append([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
		last_seen.append(Vector3.ZERO)
		seen_age.append(-1.0)
		seen.append(false)
	return valid

func advance(delta: float, grid: Node, drones: Array) -> void:
	if not valid or succeeded or failed:
		return
	tick += 1
	elapsed += delta
	# Reflect along the route, retaining elapsed time through turns.
	var axis := (route_end - route_start).normalized()
	var length := route_start.distance_to(route_end)
	var distance := fposmod(elapsed * FRAME_SPEED, 2.0 * length)
	var forward := distance < length
	frame = route_start + axis * (distance if forward else 2.0 * length - distance)
	velocity = axis * FRAME_SPEED * (1.0 if forward else -1.0)
	var contact := false
	var all_in_shape := true
	for i in range(drones.size()):
		var pos: Vector3 = drones[i].global_position
		if mode == "following":
			var relative := frame - pos
			var heading: Vector3 = drones[i].get_node("Navigator").sensor_heading
			var visible: bool = relative.length() <= grid.cone_length_voxels * grid.cell_size
			visible = visible and (relative.is_zero_approx() or heading.dot(relative.normalized()) >= cos(deg_to_rad(grid.cone_fov_degrees * 0.5)))
			visible = visible and not grid.trace_direct_cells(grid.world_to_grid(pos), grid.world_to_grid(frame)).is_empty()
			if visible:
				last_seen[i] = relative
				if not seen[i] and seen_age[i] > 0.0:
					reacquisition_sum += seen_age[i]
					reacquisitions += 1
				seen_age[i] = 0.0
				if relative.length() >= BAND_MIN and relative.length() <= BAND_MAX:
					credits[i] += delta / drones.size()
					contact = true
				distance_error += absf(relative.length() - (BAND_MIN + BAND_MAX) * 0.5)
				distance_samples += 1
			else:
				if seen_age[i] >= 0.0:
					seen_age[i] += delta
			seen[i] = visible
			var observed: Vector3 = relative if visible else last_seen[i]
			var motion := velocity if visible else Vector3.ZERO
			observations[i] = [observed.x, observed.y, observed.z, motion.x, motion.y, motion.z,
				float(visible), maxf(seen_age[i], 0.0), float(seen_age[i] >= 0.0), 0.0, 0.0, 0.0]
		else:
			var error: Vector3 = frame + slots[i] - pos
			var magnitude := error.length()
			squared_error += magnitude * magnitude * delta
			worst_error = maxf(worst_error, magnitude)
			all_in_shape = all_in_shape and magnitude <= SLOT_TOLERANCE
			credits[i] -= magnitude * magnitude * delta / drones.size()
			var neighbor_error := Vector3.ZERO
			var neighbors: Array[int] = []
			for j in range(drones.size()):
				if j != i:
					neighbors.append(j)
			neighbors.sort_custom(func(a: int, b: int) -> bool:
				var da := pos.distance_squared_to(drones[a].global_position)
				var db := pos.distance_squared_to(drones[b].global_position)
				return a < b if da == db else da < db)
			for j in neighbors.slice(0, 3):
				neighbor_error += frame + slots[j] - drones[j].global_position
			neighbor_error /= maxi(1, mini(3, neighbors.size()))
			observations[i] = [error.x, error.y, error.z, velocity.x, velocity.y, velocity.z, 1.0, 0.0, 1.0,
				neighbor_error.x, neighbor_error.y, neighbor_error.z]
			for j in range(i):
				var separation: float = pos.distance_to(drones[j].global_position)
				min_separation = minf(min_separation, separation)
				if separation < MIN_SEPARATION:
					credits[i] -= delta
	if mode == "following":
		if contact:
			contact_time += delta
			loss = 0.0
		else:
			loss += delta
			longest_loss = maxf(longest_loss, loss)
		failed = loss > LOSS_LIMIT
		succeeded = elapsed >= WINDOW_SECONDS and contact_time >= WINDOW_SECONDS * 0.6 and not failed
		if elapsed >= WINDOW_SECONDS and not succeeded:
			failed = true
	else:
		if all_in_shape:
			dwell += delta
			shape_time += delta
		else:
			dwell = 0.0
		succeeded = dwell >= DWELL_SECONDS and elapsed * FRAME_SPEED >= length * 0.8
		failed = elapsed >= WINDOW_SECONDS and not succeeded

func metrics(agent_count: int) -> Dictionary:
	return {"contact_fraction": contact_time / maxf(elapsed, 0.001),
		"distance_error": distance_error / maxi(distance_samples, 1), "longest_loss": longest_loss,
		"reacquisition_seconds": reacquisition_sum / maxi(reacquisitions, 1),
		"formation_rms": sqrt(squared_error / maxf(elapsed * agent_count, 0.001)),
		"formation_worst": worst_error, "formation_time": shape_time,
		"minimum_separation": min_separation if is_finite(min_separation) else 0.0}

func take_credit(index: int) -> float:
	var credit := credits[index]
	credits[index] = 0.0
	return credit

