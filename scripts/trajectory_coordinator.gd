
extends Node

const PREDICTION_HORIZON: int = 20
const EXECUTION_HORIZON: int = 3
const HISTORY_LENGTH: int = 20
const EXPECTED_DRONES: int = 3

@export var grid_manager_path: NodePath = NodePath("../GridManager")
@export var minimum_separation: float = 2.0

var grid_manager: Node

# Submitted plans waiting for all three agents.
var pending_plans: Dictionary = {}

# Latest accepted 20-step plans, indexed by drone_id.
var active_plans: Dictionary = {}

# Recent world positions for each drone.
var position_history: Dictionary = {}

var batch_in_progress: bool = false
var batch_started_frame: int = -1

var last_conflict_count: int = 0
var _last_reset_frame: int = -1


func _ready() -> void:
	add_to_group("trajectory_coordinator")
	grid_manager = get_node_or_null(grid_manager_path)

	if not is_instance_valid(grid_manager):
		push_error("TrajectoryCoordinator: GridManager not found at %s" % grid_manager_path)
		return

	set_physics_process(true)


func _physics_process(_delta: float) -> void:
	_update_position_history()

	if not batch_in_progress:
		return

	# Give navigators at least one physics frame to start their batch.
	if Engine.get_physics_frames() <= batch_started_frame:
		return

	var all_finished := true

	for drone in _get_drones():
		var navigator = drone.get_node_or_null("Navigator")

		if is_instance_valid(navigator) and navigator.has_target:
			all_finished = false
			break

	if all_finished:
		batch_in_progress = false
		_shift_active_plans()


# =========================================================
# DRONE DISCOVERY
# =========================================================

func _get_drones() -> Array[Node3D]:
	var result: Array[Node3D] = []

	if not get_tree():
		return result

	for node in get_tree().get_nodes_in_group("drones"):
		if node is Node3D and not node.is_queued_for_deletion():
			result.append(node)

	result.sort_custom(
		func(a: Node3D, b: Node3D) -> bool:
			return _drone_id(a) < _drone_id(b)
	)

	return result


func _drone_id(drone: Node) -> int:
	if "drone_id" in drone:
		return int(drone.drone_id)

	return int(drone.get_instance_id())


func has_pending_plan(drone_id: int) -> bool:
	return pending_plans.has(drone_id)


# =========================================================
# POSITION HISTORY
# =========================================================

func _update_position_history() -> void:
	for drone in _get_drones():
		var drone_id := _drone_id(drone)
		var history: Array = position_history.get(drone_id, [])

		var current_position: Vector3 = drone.global_position

		if history.is_empty():
			history.append(current_position)
		elif history[history.size() - 1].distance_to(current_position) >= 0.05:
			history.append(current_position)

		while history.size() > HISTORY_LENGTH:
			history.pop_front()

		position_history[drone_id] = history


func _normalized_position(world_position: Vector3) -> Array[float]:
	var cell: Vector3i = grid_manager.world_to_grid(world_position)
	var size: Vector3i = grid_manager.grid_size

	return [
		_normalize_axis(cell.x, size.x),
		_normalize_axis(cell.y, size.y),
		_normalize_axis(cell.z, size.z)
	]


func _normalize_axis(value: int, size: int) -> float:
	return clampf(
		(float(value) / float(maxi(size - 1, 1))) * 2.0 - 1.0,
		-1.0,
		1.0
	)


# =========================================================
# TEAMMATE OBSERVATIONS
# =========================================================

# Returns 240 floats:
# For each of the other two drones:
#   20 historical positions * 3 coordinates = 60
#   20 predicted positions * 3 coordinates = 60
#
# Total: 2 * 120 = 240.

func get_teammate_features(observer_id: int) -> Array[float]:
	var result: Array[float] = []
	var drones := _get_drones()
	var teammate_count := 0

	for drone in drones:
		var drone_id := _drone_id(drone)

		if drone_id == observer_id:
			continue

		if teammate_count >= EXPECTED_DRONES - 1:
			break

		_append_history_features(result, drone)
		_append_plan_features(result, drone)

		teammate_count += 1

	# Keep the observation size fixed if a teammate is temporarily missing.
	while teammate_count < EXPECTED_DRONES - 1:
		for i in range(HISTORY_LENGTH * 6):
			result.append(0.0)
		teammate_count += 1

	return result


func _append_history_features(result: Array[float], drone: Node3D) -> void:
	var drone_id := _drone_id(drone)
	var history: Array = position_history.get(drone_id, [])

	var selected: Array = history.duplicate()

	if selected.is_empty():
		selected.append(drone.global_position)

	while selected.size() < HISTORY_LENGTH:
		selected.insert(0, selected[0])

	if selected.size() > HISTORY_LENGTH:
		selected = selected.slice(selected.size() - HISTORY_LENGTH)

	for position in selected:
		result.append_array(_normalized_position(position))


func _append_plan_features(result: Array[float], drone: Node3D) -> void:
	var drone_id := _drone_id(drone)
	var plan: Array = active_plans.get(drone_id, [])

	var fallback_cell: Vector3i = grid_manager.world_to_grid(drone.global_position)

	var selected: Array = plan.duplicate()

	if selected.is_empty():
		selected.append(fallback_cell)

	while selected.size() < PREDICTION_HORIZON:
		selected.append(selected[selected.size() - 1])

	if selected.size() > PREDICTION_HORIZON:
		selected = selected.slice(0, PREDICTION_HORIZON)

	for cell in selected:
		var world_position: Vector3 = grid_manager.grid_to_world(cell)
		result.append_array(_normalized_position(world_position))


# =========================================================
# PLAN SUBMISSION AND SYNCHRONIZATION
# =========================================================

func submit_trajectory(
	drone: Node3D,
	trajectory: Array[Vector3i]
) -> bool:
	if not is_instance_valid(drone):
		return false

	if batch_in_progress:
		return false

	if trajectory.size() != PREDICTION_HORIZON:
		push_error(
			"Drone %d submitted %d waypoints; expected %d."
			% [_drone_id(drone), trajectory.size(), PREDICTION_HORIZON]
		)
		return false

	var drone_id := _drone_id(drone)

	# Do not let an agent overwrite its plan while waiting for teammates.
	if pending_plans.has(drone_id):
		return false

	pending_plans[drone_id] = {
		"drone": drone,
		"trajectory": trajectory.duplicate()
	}

	_try_commit_plans()
	return true


func _try_commit_plans() -> void:
	var drones := _get_drones()

	if drones.size() != EXPECTED_DRONES:
		return

	for drone in drones:
		if not pending_plans.has(_drone_id(drone)):
			return

	var plans: Dictionary = {}

	for drone in drones:
		var drone_id := _drone_id(drone)
		var submitted: Array = pending_plans[drone_id]["trajectory"]

		plans[drone_id] = _validate_plan(drone, submitted)

	_resolve_collisions(drones, plans)

	# All three plans have been considered before any drone starts moving.
	active_plans = plans.duplicate(true)

	for drone in drones:
		var drone_id := _drone_id(drone)
		var navigator = drone.get_node_or_null("Navigator")

		if not is_instance_valid(navigator):
			push_error("Missing Navigator on drone %d." % drone_id)
			continue

		var batch: Array[Vector3i] = []
		var plan: Array = active_plans[drone_id]

		for i in range(EXECUTION_HORIZON):
			batch.append(plan[i])

		if not navigator.set_trajectory_batch(batch, EXECUTION_HORIZON):
			push_warning("Drone %d could not construct its execution path." % drone_id)

	pending_plans.clear()

	batch_in_progress = true
	batch_started_frame = Engine.get_physics_frames()


# =========================================================
# STATIC GRID VALIDATION
# =========================================================

func _validate_plan(
	drone: Node3D,
	submitted: Array
) -> Array[Vector3i]:
	var result: Array[Vector3i] = []

	var previous: Vector3i = grid_manager.world_to_grid(drone.global_position)
	var size: Vector3i = grid_manager.grid_size

	for i in range(PREDICTION_HORIZON):
		var cell: Vector3i = submitted[i]

		cell.x = clampi(cell.x, 0, size.x - 1)
		cell.y = clampi(cell.y, 0, size.y - 1)
		cell.z = clampi(cell.z, 0, size.z - 1)

		# A blocked target becomes a hold at the previous valid cell.
		if not grid_manager.is_cell_strictly_free(cell):
			cell = previous

		result.append(cell)
		previous = cell

	return result


# =========================================================
# COLLISION-AWARE TRAJECTORY FILTER
# =========================================================

func _resolve_collisions(
	drones: Array[Node3D],
	plans: Dictionary
) -> void:
	last_conflict_count = 0

	var conflicted: Dictionary = {}

	# Check all three drone pairs over the entire 20-step horizon.
	for i in range(drones.size()):
		for j in range(i + 1, drones.size()):
			var drone_a: Node3D = drones[i]
			var drone_b: Node3D = drones[j]

			var id_a := _drone_id(drone_a)
			var id_b := _drone_id(drone_b)

			if _trajectories_conflict(
				drone_a,
				drone_b,
				plans[id_a],
				plans[id_b]
			):
				conflicted[id_a] = true
				conflicted[id_b] = true
				last_conflict_count += 1

	# Conservative fallback: both drones involved in a conflict hold position.
	for drone in drones:
		var drone_id := _drone_id(drone)

		if conflicted.has(drone_id):
			plans[drone_id] = _make_hold_trajectory(drone)


func _make_hold_trajectory(drone: Node3D) -> Array[Vector3i]:
	var result: Array[Vector3i] = []
	var current_cell: Vector3i = grid_manager.world_to_grid(drone.global_position)

	for i in range(PREDICTION_HORIZON):
		result.append(current_cell)

	return result


func _trajectories_conflict(
	drone_a: Node3D,
	drone_b: Node3D,
	plan_a: Array,
	plan_b: Array
) -> bool:
	var previous_a: Vector3 = drone_a.global_position
	var previous_b: Vector3 = drone_b.global_position

	for i in range(PREDICTION_HORIZON):
		var next_a: Vector3 = grid_manager.grid_to_world(plan_a[i])
		var next_b: Vector3 = grid_manager.grid_to_world(plan_b[i])

		# Relative motion between the two drones during this interval.
		var relative_start: Vector3 = previous_a - previous_b
		var relative_end: Vector3 = next_a - next_b

		var relative_delta: Vector3 = relative_end - relative_start
		var denominator: float = relative_delta.length_squared()

		var t := 0.0
		if denominator > 0.000001:
			t = clampf(
				-relative_start.dot(relative_delta) / denominator,
				0.0,
				1.0
			)

		var closest_relative_position: Vector3 = (
			relative_start + relative_delta * t
		)

		if closest_relative_position.length() < minimum_separation:
			return true

		previous_a = next_a
		previous_b = next_b

	return false


# =========================================================
# FINISHED BATCH
# =========================================================

func _shift_active_plans() -> void:
	for drone in _get_drones():
		var drone_id := _drone_id(drone)

		if not active_plans.has(drone_id):
			continue

		var plan: Array = active_plans[drone_id]

		for i in range(EXECUTION_HORIZON):
			if not plan.is_empty():
				plan.pop_front()

		while plan.size() < PREDICTION_HORIZON:
			if plan.is_empty():
				plan.append(grid_manager.world_to_grid(drone.global_position))
			else:
				plan.append(plan[plan.size() - 1])

		active_plans[drone_id] = plan


# =========================================================
# EPISODE RESET
# =========================================================

func reset_episode() -> void:
	var current_frame := Engine.get_physics_frames()

	# Multiple AIControllers may be reset during the same physics frame.
	if _last_reset_frame == current_frame:
		return

	_last_reset_frame = current_frame

	pending_plans.clear()
	active_plans.clear()
	position_history.clear()

	batch_in_progress = false
	batch_started_frame = -1
	last_conflict_count = 0

	# Let the existing SwarmController reset all drones and the environment.
	for drone in _get_drones():
		if "swarm_controller" in drone:
			var controller = drone.swarm_controller

			if is_instance_valid(controller) and controller.has_method("reset_environment"):
				controller.reset_environment()
				break
