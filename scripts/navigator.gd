
extends Node3D

@export var flight_speed: float = 100.0
@export var arrival_threshold: float = 0.5
@export var rl_mode: bool = true

@onready var grid_manager = get_node_or_null("/root/Swarm Test/GridManager")

var drone: Node3D

var current_path: Array[Vector3] = []
var current_target_pos: Vector3 = Vector3.ZERO

var has_target: bool = false
var actions_taken: int = 0

var velocity: Vector3 = Vector3.ZERO
var last_position: Vector3 = Vector3.ZERO

var last_plan_rejected: bool = false


func _ready() -> void:
	drone = get_parent() as Node3D

	if is_instance_valid(drone):
		last_position = drone.global_position
		if rl_mode and drone is RigidBody3D:
			drone.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
			drone.freeze = true

	if not is_instance_valid(grid_manager):
		push_error("Navigator: GridManager not found.")


func _physics_process(delta: float) -> void:
	if not is_instance_valid(drone):
		return

	velocity = (drone.global_position - last_position) / maxf(delta, 0.0001)
	last_position = drone.global_position

	if not rl_mode:
		return

	if has_target:
		_fly_along_path(delta)


# =========================================================
# TRAJECTORY EXECUTION
# =========================================================

# Receives the first three waypoints of the 20-waypoint RL prediction.
# Each target is routed through GridManager.find_path().
func set_trajectory_batch(
	targets: Array[Vector3i],
	execute_count: int = 3
) -> bool:
	if not is_instance_valid(drone) or not is_instance_valid(grid_manager):
		return false

	cancel_current_target()
	last_plan_rejected = false

	var new_path: Array[Vector3] = []
	var cursor: Vector3i = grid_manager.world_to_grid(drone.global_position)

	var count: int = mini(execute_count, targets.size())

	for i in range(count):
		var target: Vector3i = targets[i]

		if not grid_manager.is_within_bounds(target):
			last_plan_rejected = true
			return false

		if not grid_manager.is_cell_strictly_free(target):
			last_plan_rejected = true
			return false

		var route: Array[Vector3] = grid_manager.find_path(cursor, target)

		if route.is_empty():
			last_plan_rejected = true
			return false

		var previous_cell: Vector3i = cursor

		for point_index in range(route.size()):
			var point: Vector3 = route[point_index]
			var point_cell: Vector3i = grid_manager.world_to_grid(point)

			# find_path() can return a direct target even when A* fails.
			# Validate every segment instead of trusting a non-empty result.
			if not grid_manager.is_cell_strictly_free(point_cell):
				last_plan_rejected = true
				return false

			if not grid_manager.is_straight_path_safe(previous_cell, point_cell):
				last_plan_rejected = true
				return false

			# The first point of each route is its starting cell.
			if point_index > 0:
				new_path.append(point)

			previous_cell = point_cell

		cursor = target

	current_path = new_path
	actions_taken += 1

	if current_path.is_empty():
		has_target = false
		return true

	has_target = true
	current_target_pos = current_path[0]

	return true


# Compatibility with scripts that still call perform_action().
func perform_action(target_coord: Vector3i) -> void:
	var targets: Array[Vector3i] = [target_coord]
	set_trajectory_batch(targets, 1)


# =========================================================
# PATH FOLLOWING
# =========================================================

func _fly_along_path(delta: float) -> void:
	if current_path.is_empty():
		_finish_batch()
		return

	var target: Vector3 = current_path[0]
	var distance: float = drone.global_position.distance_to(target)

	if distance <= arrival_threshold:
		current_path.pop_front()

		if current_path.is_empty():
			_finish_batch()
		else:
			current_target_pos = current_path[0]

		return

	var direction: Vector3 = (target - drone.global_position).normalized()
	var movement: float = flight_speed * delta

	drone.global_position = drone.global_position.move_toward(
		target,
		movement
	)


func _finish_batch() -> void:
	current_path.clear()
	has_target = false
	current_target_pos = drone.global_position


func cancel_current_target() -> void:
	current_path.clear()
	has_target = false

	if is_instance_valid(drone):
		current_target_pos = drone.global_position


func reset_rl_stats() -> void:
	current_path.clear()

	has_target = false
	actions_taken = 0
	velocity = Vector3.ZERO
	last_plan_rejected = false

	if is_instance_valid(drone):
		last_position = drone.global_position
		current_target_pos = drone.global_position


func get_observation() -> Dictionary:
	return {
		"has_target": has_target,
		"current_target": current_target_pos,
		"velocity": velocity,
		"actions_taken": actions_taken
	}
