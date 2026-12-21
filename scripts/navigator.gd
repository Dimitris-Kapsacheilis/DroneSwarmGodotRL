
extends Node3D

signal navigation_cancelled(blocked: bool)

@export_range(0.001, 1000.0, 0.001, "or_greater") var flight_speed: float = 100.0
@export var rl_mode: bool = true

@export var grid_manager: GridManager

var drone: Node3D

var current_path: Array[Vector3] = []
var current_target_pos: Vector3 = Vector3.ZERO

# Keep the original edge for corner checks even after crossing a cell boundary.
var _edge_start: Vector3i
var _allow_nfz := false
var has_target: bool = false
var actions_taken: int = 0

var velocity: Vector3 = Vector3.ZERO
var last_position: Vector3 = Vector3.ZERO
var episode_distance := 0.0

var last_plan_rejected: bool = false
var sensor_heading := Vector3.FORWARD
var airframe: MeshInstance3D
var airframe_scale := Vector3.ONE


func _ready() -> void:
	drone = get_parent() as Node3D
	var ancestor := get_parent()
	while grid_manager == null and ancestor != null:
		grid_manager = ancestor.get_node_or_null("GridManager") as GridManager
		ancestor = ancestor.get_parent()

	if is_instance_valid(drone):
		last_position = drone.global_position
		if rl_mode and DisplayServer.get_name() != "headless":
			airframe = drone.get_node_or_null("MeshInstance3D") as MeshInstance3D
			if airframe:
				airframe_scale = airframe.global_basis.get_scale()
		if rl_mode and drone is RigidBody3D:
			drone.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
			drone.freeze = true

	if not is_instance_valid(grid_manager):
		push_error("Navigator: GridManager not found.")


func _physics_process(delta: float) -> void:
	if not is_instance_valid(drone):
		return

	if rl_mode and has_target:
		_fly_along_path(delta)
	velocity = (drone.global_position - last_position) / maxf(delta, 0.0001)
	last_position = drone.global_position


# =========================================================
# TRAJECTORY EXECUTION
# =========================================================

# Use the general pathfinder for callers that allow detours.
func set_trajectory_batch(
	targets: Array[Vector3i],
	execute_count: int = 3
) -> bool:
	if not is_instance_valid(drone) or not is_instance_valid(grid_manager):
		return false

	last_plan_rejected = false

	var new_path: Array[Vector3] = []
	var cursor: Vector3i = grid_manager.world_to_grid(drone.global_position)

	var count: int = mini(execute_count, targets.size())
	if count <= 0:
		last_plan_rejected = true
		return false

	for i in range(count):
		var target: Vector3i = targets[i]

		var route := grid_manager.find_path(cursor, target)
		if route.is_empty():
			last_plan_rejected = true
			return false

		# A* includes the starting center. Consecutive duplicates add no movement.
		for point_index in range(1, route.size()):
			new_path.append(route[point_index])
		cursor = target

	# Publish a replacement only after every requested leg has succeeded.
	if new_path.is_empty():
		cancel_current_target()
		return true
	current_path = new_path
	_edge_start = grid_manager.world_to_grid(drone.global_position)
	_allow_nfz = false
	actions_taken += 1
	has_target = true
	current_target_pos = current_path[0]

	return true


# Compatibility with scripts that still call perform_action().
func perform_action(target_coord: Vector3i) -> void:
	var targets: Array[Vector3i] = [target_coord]
	set_trajectory_batch(targets, 1)

func start_direct_segment(target: Vector3i, allow_nfz: bool = false) -> bool:
	if not is_instance_valid(drone) or not is_instance_valid(grid_manager):
		last_plan_rejected = true
		return false
	var cursor: Vector3i = grid_manager.world_to_grid(drone.global_position)
	var route: Array[Vector3i] = grid_manager.trace_direct_cells(cursor, target, allow_nfz)
	if route.size() < 2:
		last_plan_rejected = true
		return false

	_edge_start = cursor
	_allow_nfz = allow_nfz
	current_path.clear()
	for index in range(1, route.size()):
		current_path.append(grid_manager.grid_to_world(route[index]))
	current_target_pos = current_path[0]
	actions_taken += 1
	last_plan_rejected = false
	has_target = true
	return true


# =========================================================
# PATH FOLLOWING
# =========================================================

func _fly_along_path(delta: float) -> void:
	if current_path.is_empty():
		_finish_batch()
		return

	var target := current_path[0]
	var destination := grid_manager.world_to_grid(target)
	if not grid_manager.is_straight_path_safe(_edge_start, destination, _allow_nfz):
		cancel_current_target(true)
		return

	var direction := target - drone.global_position
	if not direction.is_zero_approx():
		set_sensor_heading(direction)
	# move_toward clamps to the center on the final tick. A fixed world-space
	# tolerance could finish on the wrong side of a voxel face.
	var before := drone.global_position
	drone.global_position = before.move_toward(target, maxf(0.0, flight_speed * delta))
	episode_distance += before.distance_to(drone.global_position)
	if drone.global_position != target:
		return

	_edge_start = destination
	current_path.pop_front()
	if current_path.is_empty():
		_finish_batch()
	else:
		current_target_pos = current_path[0]


func _finish_batch() -> void:
	current_path.clear()
	has_target = false
	current_target_pos = drone.global_position


func cancel_current_target(blocked: bool = false) -> void:
	current_path.clear()
	has_target = false
	velocity = Vector3.ZERO
	if is_instance_valid(drone):
		current_target_pos = drone.global_position
		last_position = drone.global_position
	# A controller can still have outstanding commitments between movements.
	navigation_cancelled.emit(blocked)


func set_sensor_heading(direction: Vector3) -> void:
	if direction.is_zero_approx():
		return
	sensor_heading = direction.normalized()
	if is_instance_valid(airframe):
		# Rotate the mesh only. The scanner already reads heading in world coordinates.
		var up := Vector3.FORWARD if absf(sensor_heading.dot(Vector3.UP)) > 0.99 else Vector3.UP
		airframe.global_basis = Basis.looking_at(sensor_heading, up) * Basis.from_scale(airframe_scale)


func reset_rl_stats() -> void:
	episode_distance = 0.0
	set_sensor_heading(Vector3.FORWARD)
	cancel_current_target()
	actions_taken = 0
	last_plan_rejected = false


func get_observation() -> Dictionary:
	return {
		"has_target": has_target,
		"current_target": current_target_pos,
		"velocity": velocity,
		"actions_taken": actions_taken
	}
