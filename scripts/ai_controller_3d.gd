
extends AIController3D

const Drone = preload("res://scripts/drone.gd")

# ============================================================
# SCENE REFERENCES
# ============================================================

@onready var grid_manager: GridManager = get_node_or_null(
	"/root/Swarm Test/GridManager"
) as GridManager

@onready var swarm_controller: Node = get_node_or_null(
	"/root/Swarm Test/Swarm Controller"
)

@onready var obstacle_spawner: Node = get_node_or_null(
	"/root/Swarm Test/Obstacles"
)

@onready var nfz_manager: Node = get_node_or_null(
	"/root/Swarm Test/NoFlyZoneManager"
)

var drone: Node3D = null
var navigator: Node3D = null


# ============================================================
# MPC CONFIGURATION
# ============================================================

@export_group("Trajectory MPC")

@export_range(1, 3, 1) var expected_drone_count: int = 3
var mpc_prediction_horizon := 20
var mpc_execution_steps := 3
const LOCAL_STEP_CELLS := 2
var action_mode := "trajectory"

@export var mpc_prediction_seconds: float = 2.5
@export var mpc_base_clearance: float = 2.5
@export var mpc_max_clearance: float = 5.0
@export var mpc_dynamic_prediction_samples: int = 4

@export var adaptive_horizon_enabled: bool = true
@export var reject_unsafe_first_execution_batch: bool = false

var pending_waypoints: Array[Vector3i] = []
var pending_waypoint_index: int = 0
var executing_mpc_batch: bool = false

var last_predicted_trajectory: Array[Vector3i] = []
var last_validated_horizon: int = 0
var last_minimum_clearance: float = INF


# ============================================================
# EPISODE LIMITS
# ============================================================

@export_group("Episode Limits")

@export var max_episode_steps: int = 6000
@export var coverage_threshold: float = 95.0


# ============================================================
# OBSERVATION NOISE
# ============================================================

@export_group("Observation Noise & Domain Randomization")

@export var obs_noise: bool = false
@export var position_noise_std: float = 0.02
@export var velocity_noise_std: float = 0.04
@export var range_noise_std: float = 0.03
@export var battery_noise_std: float = 0.01


# ============================================================
# SAFETY
# ============================================================

@export_group("Safety Enforcement")

@export var enforce_blocked_cells: bool = true
@export var enable_teammate_collision: bool = true
@export var enable_active_safety_abort: bool = true

@export var critical_obstacle_radius: float = 3.0
@export var obstacle_danger_radius: float = 7.0
@export var teammate_danger_radius: float = 6.0

@export var enable_nfz_detection: bool = true
var penalize_nfz_entry_in_simulation := false


# ============================================================
# OBSERVATION DIMENSIONS
# ============================================================

@export_group("Observation Dimensions")

@export var max_tracked_frontiers: int = 3
@export var max_tracked_nfz: int = 3
@export var max_tracked_obstacles: int = 3
@export var max_tracked_teammates: int = 3

@export var max_velocity_reference: float = 100.0
@export var max_distance_reference: float = 30.0
@export var prediction_horizon_seconds: float = 2.5


func get_expected_observation_size() -> int:
	var original_size: int = (
		8
		+ max_tracked_frontiers * 3
		+ max_tracked_nfz * 3
		+ max_tracked_obstacles * 8
		+ max_tracked_teammates * 8
		+ 7 * 3
	)

	var teammate_prediction_size: int = (
		max_tracked_teammates
		* mpc_prediction_horizon
		* 3
	)

	var route_features := 3 * _categorical_action_count() if action_mode == "bounded_routes" else 0
	return original_size + teammate_prediction_size + (7 if action_mode != "trajectory" else 0) + route_features


# ============================================================
# REWARDS
# ============================================================

@export_group("Rewards & Penalties")

@export var completion_bonus: float = 60.0
@export var nfz_violation_penalty: float = 25.0
@export var obstacle_collision_penalty: float = 200.0
@export var teammate_collision_penalty: float = 180.0
@export var battery_depletion_penalty: float = 15.0

@export var voxel_reward_weight: float = 0.25
@export var patrol_heat_reward_weight: float = 150.0
@export var patrol_team_gain_reward_weight: float = 200.0
@export var patrol_drone_gain_reward_weight: float = 450.0
@export var patrol_revisit_reward_weight: float = 300.0
@export var patrol_invalid_move_penalty: float = 0.05
var _previous_heat_integral := 0.0
var _previous_team_heat_gain := 0.0
var _previous_drone_heat_gain := 0.0
var _previous_revisit_events := 0
@export var time_step_penalty: float = 0.04
@export var invalid_move_penalty: float = 1.0
@export var revisit_penalty: float = 0.15
@export var dangerous_action_penalty: float = 20.0

@export_group("Potential Shaping")

@export var frontier_shaping_weight: float = 0.5
@export var obstacle_shaping_weight: float = 0.35


# ============================================================
# DYNAMIC OBSTACLE & TEAMMATE REWARDS
# ============================================================

@export_group("Dynamic Obstacle & Teammate Avoidance")

@export var obstacle_proximity_weight: float = 0.80
@export var obstacle_closing_penalty_weight: float = 0.95
@export var transit_near_miss_weight: float = 0.80

@export var teammate_proximity_weight: float = 0.35
@export var teammate_closing_penalty_weight: float = 0.30
@export var swarm_dispersion_bonus_weight: float = 0.10


# ============================================================
# INTERNAL STATE
# ============================================================

var cached_centroids: Array = []
var _cached_nfz_nodes: Array = []

var actions_taken: int = 0
var _policy_decisions := 0
var _busy_policy_actions := 0
var _rejected_moves := 0
var _static_rejections := 0
var _dynamic_rejections := 0
var _hold_actions := 0
var _started_moves := 0
var _safety_aborts := 0
var previous_coverage: float = 0.0
var previous_discovered_voxels: int = 0

var violated: bool = false
var hit_obstacle: bool = false
var hit_teammate: bool = false
var battery_depleted: bool = false

var _signals_connected: bool = false

var _prev_frontier_dist: float = -1.0
var _current_frontier_dist: float = -1.0

var _prev_nearest_obstacle_dist: float = -1.0
var _current_nearest_obstacle_dist: float = -1.0
var _current_nearest_closing_speed: float = 0.0

var _invalid_move_penalized: bool = false
var _waypoint_aborted_due_to_hazard: bool = false

var _transit_min_obstacle_dist: float = INF
var _current_obstacle_distances: Array[float] = []

var recent_positions: Array[Vector3i] = []
const MAX_RECENT_POSITIONS: int = 8

var _terminal_snapshot: Array = [
	0.0, 0.0, 0.0, 0.0, 0.0, 0.0
]

const DIRECTIONS: Array[Vector3i] = [
	Vector3i(1, 0, 0),
	Vector3i(-1, 0, 0),
	Vector3i(0, 1, 0),
	Vector3i(0, -1, 0),
	Vector3i(0, 0, 1),
	Vector3i(0, 0, -1),
	Vector3i(0, 0, 0)
]
const ROUTE_STRIDE := 2
const ROUTE_DIAGONALS: Array[Vector3i] = [
	Vector3i(1, 1, 0), Vector3i(1, -1, 0), Vector3i(-1, 1, 0), Vector3i(-1, -1, 0),
	Vector3i(1, 0, 1), Vector3i(1, 0, -1), Vector3i(-1, 0, 1), Vector3i(-1, 0, -1),
	Vector3i(0, 1, 1), Vector3i(0, 1, -1), Vector3i(0, -1, 1), Vector3i(0, -1, -1),
]


# ============================================================
# INITIALIZATION
# ============================================================

func _ready() -> void:
	super._ready()

	_resolve_drone_and_navigator()
	_connect_drone_signals()

	if expected_drone_count != 3:
		push_warning(
			"MPC is configured for %d drones. The intended setup uses 3."
			% expected_drone_count
		)


func _resolve_drone_and_navigator() -> void:
	var parent: Node = get_parent()

	if not is_instance_valid(parent):
		return

	if parent is Drone or parent.has_signal("collided"):
		drone = parent as Node3D
		navigator = parent.get_node_or_null("Navigator") as Node3D

	elif parent.name == "Navigator" or _has_property(parent, "drone"):
		navigator = parent as Node3D

		if _has_property(parent, "drone"):
			var parent_drone = parent.get("drone")

			if is_instance_valid(parent_drone):
				drone = parent_drone as Node3D
			else:
				drone = parent.get_parent() as Node3D
		else:
			drone = parent.get_parent() as Node3D

	else:
		drone = parent as Node3D
		navigator = parent.get_node_or_null("Navigator") as Node3D


func _has_property(object: Object, property_name: String) -> bool:
	if not is_instance_valid(object):
		return false

	for property in object.get_property_list():
		if property.name == property_name:
			return true

	return false


# ============================================================
# PHYSICS PROCESS
# ============================================================

func _physics_process(_delta: float) -> void:
	if done or violated or hit_obstacle or hit_teammate or battery_depleted:
		return

	if not _signals_connected or not is_instance_valid(drone):
		_resolve_drone_and_navigator()
		_connect_drone_signals()

	if not is_instance_valid(drone):
		return

	var drone_pos: Vector3 = drone.global_position

	# Battery monitoring.
	if _has_property(drone, "current_battery"):
		if float(drone.get("current_battery")) <= 0.0:
			battery_depleted = true

			if is_instance_valid(swarm_controller):
				swarm_controller.trigger_swarm_failure(
					"Battery Depleted (" + drone.name + ")",
					actions_taken
				)

			return

	# NFZ monitoring.
	if (enable_nfz_detection or penalize_nfz_entry_in_simulation) and _is_inside_any_nfz(drone_pos):
		violated = true
		if is_instance_valid(navigator):
			navigator.cancel_current_target()

		if is_instance_valid(swarm_controller):
			swarm_controller.trigger_swarm_failure(
				"NFZ Violation (" + drone.name + ")",
				actions_taken
			)

		return

	_track_transit_obstacle_proximity(drone_pos)

	if (
		enable_active_safety_abort
		and is_instance_valid(navigator)
		and _navigator_has_target()
	):
		_check_imminent_obstacle_danger(drone_pos)

	# Dispatch the next waypoint only after the current one finishes.
	if executing_mpc_batch and is_instance_valid(navigator):
		if not _navigator_has_target():
			_dispatch_next_mpc_waypoint()


func _navigator_has_target() -> bool:
	if not is_instance_valid(navigator):
		return false

	return bool(navigator.get("has_target"))


# ============================================================
# COLLISION AND ACTIVE SAFETY
# ============================================================

func _connect_drone_signals() -> void:
	if _signals_connected or not is_instance_valid(drone):
		return

	if drone.has_signal("collided"):
		if not drone.is_connected("collided", _on_drone_collided):
			drone.connect("collided", _on_drone_collided)

		_signals_connected = true


func _on_drone_collided(collider: Node) -> void:
	if done or violated or hit_obstacle or hit_teammate or battery_depleted:
		return

	if not is_instance_valid(collider):
		return

	if collider.is_in_group("drones") or collider is Drone:
		if not enable_teammate_collision:
			return

		hit_teammate = true

		if is_instance_valid(swarm_controller):
			swarm_controller.trigger_swarm_failure(
				"Teammate Collision (%s with %s)" % [
					drone.name,
					collider.name
				],
				actions_taken
			)

	else:
		hit_obstacle = true

		var obstacle_type: String = _resolve_obstacle_type(collider)

		if is_instance_valid(swarm_controller):
			swarm_controller.trigger_swarm_failure(
				"Obstacle Collision [%s] (%s)" % [
					obstacle_type,
					drone.name
				],
				actions_taken
			)


func _resolve_obstacle_type(collider: Node) -> String:
	if not is_instance_valid(collider):
		return "UNKNOWN_OBSTACLE"

	var tag: Node = collider.get_node_or_null("ObstacleTag")

	if tag == null and is_instance_valid(collider.get_parent()):
		tag = collider.get_parent().get_node_or_null("ObstacleTag")

	if tag == null:
		tag = collider.find_child("ObstacleTag", true, false)

	if tag != null and _has_property(tag, "category"):
		return str(tag.get("category"))

	if collider.is_in_group("obstacles"):
		return collider.name

	if is_instance_valid(collider.get_parent()):
		if collider.get_parent().is_in_group("obstacles"):
			return collider.get_parent().name

	return "STATIC_STRUCTURE"


func _check_imminent_obstacle_danger(drone_pos: Vector3) -> void:
	if not is_instance_valid(navigator) or not _navigator_has_target():
		return

	var target_pos: Vector3 = navigator.get("current_target_pos")
	var flight_vector: Vector3 = target_pos - drone_pos

	if flight_vector.length() < 0.1:
		return

	var should_abort := false

	# Static grid safety.
	if enforce_blocked_cells and is_instance_valid(grid_manager):
		var current_grid: Vector3i = _get_current_grid_pos()
		var target_grid: Vector3i = grid_manager.world_to_grid(target_pos)

		# IMPORTANT: abort when the path is NOT safe.
		if not grid_manager.is_straight_path_safe(
			current_grid,
			target_grid, penalize_nfz_entry_in_simulation
		):
			should_abort = true

	# Dynamic obstacle safety.
	if not should_abort:
		for obstacle in _get_obstacles():
			var obstacle_pos: Vector3 = obstacle.global_position

			if drone_pos.distance_to(obstacle_pos) > obstacle_danger_radius:
				continue

			var closest: Vector3 = Geometry3D.get_closest_point_to_segment(
				obstacle_pos,
				drone_pos,
				target_pos
			)

			var clearance: float = obstacle_pos.distance_to(closest)

			if clearance < critical_obstacle_radius:
				should_abort = true
				break

	# Teammate safety.
	if not should_abort and enable_teammate_collision:
		for teammate in _get_teammates():
			var team_pos: Vector3 = teammate.global_position

			if drone_pos.distance_to(team_pos) > teammate_danger_radius:
				continue

			var closest: Vector3 = Geometry3D.get_closest_point_to_segment(
				team_pos,
				drone_pos,
				target_pos
			)

			var clearance: float = team_pos.distance_to(closest)

			if clearance < critical_obstacle_radius * 0.75:
				should_abort = true
				break

	if should_abort:
		if navigator.has_method("cancel_current_target"):
			navigator.cancel_current_target()

		pending_waypoints.clear()
		pending_waypoint_index = 0
		executing_mpc_batch = false
		_waypoint_aborted_due_to_hazard = true
		_safety_aborts += 1


func _track_transit_obstacle_proximity(drone_pos: Vector3) -> void:
	for obstacle in _get_obstacles():
		var distance: float = drone_pos.distance_to(
			obstacle.global_position
		)

		_transit_min_obstacle_dist = minf(
			_transit_min_obstacle_dist,
			distance
		)


func _get_current_grid_pos() -> Vector3i:
	if not is_instance_valid(drone) or not is_instance_valid(grid_manager):
		return Vector3i.ZERO

	return grid_manager.world_to_grid(drone.global_position)


# ============================================================
# MPC ACTION SPACE
# ============================================================

func get_action_space() -> Dictionary:
	var action_count := _categorical_action_count()
	if action_count > 0:
		return {"flight_waypoint": {"action_type": "discrete", "size": action_count}}
	return {
		"flight_waypoint": {
			"action_type": "continuous",
			"size": mpc_prediction_horizon * 3
		}
	}

func _categorical_action_count() -> int:
	if action_mode == "bounded_routes":
		return DIRECTIONS.size() + ROUTE_DIAGONALS.size()
	return DIRECTIONS.size() if action_mode == "discrete" else 0

func configure_actions(mode: String, prediction_horizon: int, execution_steps: int, decision_ticks: int) -> void:
	action_mode = mode if mode in ["local_step", "discrete", "bounded_routes"] else "trajectory"
	if action_mode in ["trajectory", "bounded_routes"]:
		mpc_prediction_horizon = maxi(1, prediction_horizon)
		mpc_execution_steps = clampi(execution_steps, 1, mpc_prediction_horizon)
	else:
		mpc_prediction_horizon = 1
		mpc_execution_steps = 1
		var simulated_tick := Engine.time_scale / Engine.physics_ticks_per_second
		mpc_prediction_seconds = decision_ticks * simulated_tick


# ============================================================
# MPC ACTION PARSING
# ============================================================

func is_ready_for_decision() -> bool:
	return not done and not needs_reset and not executing_mpc_batch and not _navigator_has_target()


func set_action(action) -> void:
	if done or needs_reset or (is_instance_valid(swarm_controller) and swarm_controller.swarm_failed):
		return

	if (
		not is_instance_valid(drone)
		or not is_instance_valid(navigator)
		or not is_instance_valid(grid_manager)
	):
		return

	_policy_decisions += 1
	# Do not overwrite a trajectory that is currently executing.
	if _navigator_has_target() or executing_mpc_batch:
		_busy_policy_actions += 1
		return

	var values: Array[float] = _extract_action_values(action)
	var action_count := _categorical_action_count()
	var mpc_action_size := 1 if action_count > 0 else mpc_prediction_horizon * 3

	if values.size() != mpc_action_size:
		push_warning(
			"MPC received %d action values; expected %d."
			% [values.size(), mpc_action_size]
		)

		_reject_move()
		return

	var predicted_points: Array[Vector3i]
	if action_count > 0:
		var index := int(values[0])
		if values[0] != float(index) or index < 0 or index >= action_count:
			_reject_move()
			return
		var cell := _get_current_grid_pos()
		if action_mode == "bounded_routes":
			predicted_points = _bounded_route(cell, index, mpc_prediction_horizon)
		else:
			predicted_points = [_direction_sample(cell, index)]
	elif action_mode == "local_step":
		var offset := Vector3(values[0], values[1], values[2]).clamp(-Vector3.ONE, Vector3.ONE)
		predicted_points = [_get_current_grid_pos() + Vector3i((offset * LOCAL_STEP_CELLS).round())]
	else:
		predicted_points = _decode_trajectory(values)

	actions_taken += 1
	_plan_and_execute_mpc_trajectory(predicted_points)

func _bounded_route(cell: Vector3i, index: int, length: int) -> Array[Vector3i]:
	var direction := DIRECTIONS[index] if index < DIRECTIONS.size() else ROUTE_DIAGONALS[index - DIRECTIONS.size()]
	var maximum: Vector3i = grid_manager.grid_size - Vector3i.ONE
	var route: Array[Vector3i] = []
	for _step in range(length):
		var next := cell + direction * ROUTE_STRIDE
		# Reflect at the world boundary only. The safety planner checks the selected route.
		for axis in range(3):
			if next[axis] < 0:
				next[axis] = ROUTE_STRIDE if cell[axis] == 0 else 0
				direction[axis] *= -1
			elif next[axis] > maximum[axis]:
				next[axis] = maximum[axis] - ROUTE_STRIDE if cell[axis] == maximum[axis] else maximum[axis]
				direction[axis] *= -1
		cell = next.clamp(Vector3i.ZERO, maximum)
		route.append(cell)
	return route

func _reject_move(reason: String = "") -> void:
	_invalid_move_penalized = true
	_rejected_moves += 1
	if reason == "static":
		_static_rejections += 1
	elif reason == "dynamic":
		_dynamic_rejections += 1


func _extract_action_values(action) -> Array[float]:
	var result: Array[float] = []
	var raw = action

	if action is Dictionary:
		if not action.has("flight_waypoint"):
			return result

		raw = action["flight_waypoint"]
	if (raw is int or raw is float) and is_finite(float(raw)):
		result.append(float(raw))
		return result

	if (
		raw is Array
		or raw is PackedFloat32Array
		or raw is PackedFloat64Array
		or raw is PackedInt32Array
		or raw is PackedInt64Array
	):
		for value in raw:
			if (not value is float and not value is int) or not is_finite(float(value)):
				return []
			result.append(float(value))

	return result


func _decode_trajectory(values: Array[float]) -> Array[Vector3i]:
	var trajectory: Array[Vector3i] = []

	var current_grid_size: Vector3i = grid_manager.grid_size

	for i in range(mpc_prediction_horizon):
		var index: int = i * 3

		var x: float = (
			clampf(values[index], -1.0, 1.0) + 1.0
		) * 0.5

		var y: float = (
			clampf(values[index + 1], -1.0, 1.0) + 1.0
		) * 0.5

		var z: float = (
			clampf(values[index + 2], -1.0, 1.0) + 1.0
		) * 0.5

		var coord := Vector3i(
			clampi(
				roundi(x * float(current_grid_size.x - 1)),
				0,
				current_grid_size.x - 1
			),
			clampi(
				roundi(y * float(current_grid_size.y - 1)),
				0,
				current_grid_size.y - 1
			),
			clampi(
				roundi(z * float(current_grid_size.z - 1)),
				0,
				current_grid_size.z - 1
			)
		)

		trajectory.append(coord)

	return trajectory


# ============================================================
# MPC TRAJECTORY VALIDATION
# ============================================================

func _plan_and_execute_mpc_trajectory(
	predicted_points: Array[Vector3i]
) -> void:
	pending_waypoints.clear()
	pending_waypoint_index = 0

	last_predicted_trajectory = predicted_points.duplicate()
	last_validated_horizon = 0
	last_minimum_clearance = INF

	var previous_coord: Vector3i = _get_current_grid_pos()
	var previous_world: Vector3 = drone.global_position

	var validated_points: Array[Vector3i] = []
	var requested_movement := false
	var rejection := ""
	var obstacles := _get_obstacles()
	var teammates := _get_teammates()

	for i in range(predicted_points.size()):
		var candidate: Vector3i = predicted_points[i]

		if candidate == previous_coord:
			continue
		requested_movement = true

		if grid_manager.trace_direct_cells(previous_coord, candidate, penalize_nfz_entry_in_simulation).is_empty():
			rejection = "static"
			if adaptive_horizon_enabled:
				break

			_reject_move(rejection)
			return

		var candidate_world: Vector3 = grid_manager.grid_to_world(
			candidate
		)

		var clearance: float = _evaluate_dynamic_clearance(
			previous_world,
			candidate_world,
			i, obstacles, teammates
		)

		last_minimum_clearance = minf(
			last_minimum_clearance,
			clearance
		)

		var required_clearance: float = _get_adaptive_clearance(i, teammates)

		if clearance < required_clearance:
			rejection = "dynamic"
			if adaptive_horizon_enabled:
				break

			_reject_move(rejection)
			return

		validated_points.append(candidate)

		previous_coord = candidate
		previous_world = candidate_world

		last_validated_horizon = i + 1

	if not requested_movement:
		_hold_actions += 1
		return
	if reject_unsafe_first_execution_batch and validated_points.size() < mpc_execution_steps:
		_reject_move(rejection)
		return

	var execution_count: int = mini(
		mpc_execution_steps,
		validated_points.size()
	)

	if execution_count <= 0:
		_reject_move(rejection)
		return

	for i in range(execution_count):
		pending_waypoints.append(validated_points[i])

	executing_mpc_batch = true
	_dispatch_next_mpc_waypoint()


func _dispatch_next_mpc_waypoint() -> void:
	if not executing_mpc_batch:
		return

	if not is_instance_valid(navigator):
		pending_waypoints.clear()
		pending_waypoint_index = 0
		executing_mpc_batch = false
		return

	if _navigator_has_target():
		return

	if pending_waypoint_index >= pending_waypoints.size():
		pending_waypoints.clear()
		pending_waypoint_index = 0
		executing_mpc_batch = false
		return

	var target: Vector3i = pending_waypoints[pending_waypoint_index]
	if not navigator.start_direct_segment(target, penalize_nfz_entry_in_simulation):
		_reject_move("static")
		pending_waypoints.clear()
		pending_waypoint_index = 0
		executing_mpc_batch = false
		return

	if pending_waypoint_index == 0:
		_started_moves += 1
	pending_waypoint_index += 1


# ============================================================
# ADAPTIVE MPC CLEARANCE
# ============================================================

func _get_adaptive_clearance(step_index: int, teammates: Array) -> float:
	var clearance: float = mpc_base_clearance

	var horizon_fraction: float = (
		float(step_index + 1)
		/ float(maxi(mpc_prediction_horizon, 1))
	)

	clearance += horizon_fraction * 0.75

	for teammate in teammates:
		var relative_position: Vector3 = (
			teammate.global_position - drone.global_position
		)

		var relative_velocity: Vector3 = (
			_get_node_velocity(teammate) - _get_drone_velocity()
		)

		var distance: float = relative_position.length()

		if distance < 0.001:
			continue

		var closing_speed: float = -(
			relative_position.dot(relative_velocity) / distance
		)

		if closing_speed > 0.0:
			clearance += minf(closing_speed * 0.15, 1.0)

	return clampf(
		clearance,
		mpc_base_clearance,
		mpc_max_clearance
	)


func _evaluate_dynamic_clearance(
	drone_start: Vector3,
	drone_end: Vector3,
	trajectory_index: int,
	obstacles: Array,
	teammates: Array
) -> float:
	var minimum_clearance: float = INF

	# This segment occupies its own interval in the full MPC horizon.
	# Do not restart the prediction clock at zero for every segment.
	var segment_start_time: float = (
		float(trajectory_index)
		/ float(maxi(mpc_prediction_horizon, 1))
	) * mpc_prediction_seconds

	var segment_end_time: float = (
		float(trajectory_index + 1)
		/ float(maxi(mpc_prediction_horizon, 1))
	) * mpc_prediction_seconds

	for sample in range(1, mpc_dynamic_prediction_samples + 1):
		var fraction: float = (
			float(sample)
			/ float(maxi(mpc_dynamic_prediction_samples, 1))
		)

		var sample_time: float = lerpf(
			segment_start_time,
			segment_end_time,
			fraction
		)

		var projected_drone: Vector3 = drone_start.lerp(
			drone_end,
			fraction
		)

		for obstacle in obstacles:
			var obstacle_pos: Vector3 = obstacle.global_position
			var obstacle_vel: Vector3 = _extract_velocity(obstacle)

			var projected_obstacle: Vector3 = (
				obstacle_pos + obstacle_vel * sample_time
			)

			minimum_clearance = minf(
				minimum_clearance,
				projected_drone.distance_to(projected_obstacle)
			)

		for teammate in teammates:
			var team_pos: Vector3 = teammate.global_position
			var team_vel: Vector3 = _get_node_velocity(teammate)

			var projected_team: Vector3 = (
				team_pos + team_vel * sample_time
			)

			minimum_clearance = minf(
				minimum_clearance,
				projected_drone.distance_to(projected_team)
			)

	if minimum_clearance == INF:
		return mpc_max_clearance

	return minimum_clearance


# ============================================================
# OBSERVATIONS
# ============================================================

func _direction_sample(cell: Vector3i, direction: int) -> Vector3i:
	if action_mode == "bounded_routes":
		return _bounded_route(cell, direction, 1)[0]
	if action_mode == "local_step":
		return cell + DIRECTIONS[direction] * LOCAL_STEP_CELLS
	return grid_manager.get_adjacent_octree_center(cell, direction)

func get_obs() -> Dictionary:
	var expected_size: int = get_expected_observation_size()

	if (
		not is_instance_valid(drone)
		or not is_instance_valid(grid_manager)
	):
		var empty_obs: Array[float] = []
		empty_obs.resize(expected_size)
		empty_obs.fill(0.0)

		return {
			"obs": empty_obs,
			"_metrics": _terminal_snapshot
		}

	var pos: Vector3 = drone.global_position
	var vel: Vector3 = _get_drone_velocity()

	var grid_limits := Vector3(grid_manager.grid_size) * grid_manager.cell_size

	var norm_pos := Vector3(
		pos.x / maxf(grid_limits.x, 1.0),
		pos.y / maxf(grid_limits.y, 1.0),
		pos.z / maxf(grid_limits.z, 1.0)
	)

	var norm_vel: Vector3 = vel / maxf(max_velocity_reference, 0.001)

	var coverage: float = (
		grid_manager.get_coverage_percentage() / 100.0
	)
	if grid_manager.is_patrol():
		coverage = grid_manager.patrol_heat.heat_percent / 100.0

	var battery_ratio: float = _get_battery_ratio()

	var obs: Array[float] = [
		_noisy(norm_pos.x, position_noise_std, 0.0, 1.0),
		_noisy(norm_pos.y, position_noise_std, 0.0, 1.0),
		_noisy(norm_pos.z, position_noise_std, 0.0, 1.0),

		_noisy(norm_vel.x, velocity_noise_std, -1.0, 1.0),
		_noisy(norm_vel.y, velocity_noise_std, -1.0, 1.0),
		_noisy(norm_vel.z, velocity_noise_std, -1.0, 1.0),

		coverage,
		_noisy(battery_ratio, battery_noise_std, 0.0, 1.0)
	]

	# --------------------------------------------------------
	# 1. FRONTIERS
	# --------------------------------------------------------

	var centroids: Array[Vector3] = grid_manager.get_frontier_centroids(
		max_tracked_frontiers, pos
	)

	centroids.sort_custom(
		func(a: Vector3, b: Vector3) -> bool:
			return pos.distance_squared_to(a) < pos.distance_squared_to(b)
	)

	cached_centroids = centroids

	for i in range(max_tracked_frontiers):
		if i < centroids.size():
			var rel: Vector3 = (
				centroids[i] - pos
			) / maxf(max_distance_reference, 0.001)

			obs.append_array([
				_noisy(rel.x, range_noise_std, -1.0, 1.0),
				_noisy(rel.y, range_noise_std, -1.0, 1.0),
				_noisy(rel.z, range_noise_std, -1.0, 1.0)
			])
		else:
			obs.append_array([1.0, 1.0, 1.0])

	# --------------------------------------------------------
	# 2. NFZs
	# --------------------------------------------------------

	var nfz_mappings: Array = []

	for zone in _get_nfz_nodes():
		var relative: Vector3 = _get_relative_vector_to_nfz_aabb(
			pos,
			zone
		)

		nfz_mappings.append({
			"distance": relative.length(),
			"relative": relative
		})

	nfz_mappings.sort_custom(
		func(a: Dictionary, b: Dictionary) -> bool:
			return float(a["distance"]) < float(b["distance"])
	)

	for i in range(max_tracked_nfz):
		if i < nfz_mappings.size():
			var rel: Vector3 = (
				nfz_mappings[i]["relative"]
				/ maxf(max_distance_reference, 0.001)
			)

			obs.append_array([
				_noisy(rel.x, range_noise_std, -1.0, 1.0),
				_noisy(rel.y, range_noise_std, -1.0, 1.0),
				_noisy(rel.z, range_noise_std, -1.0, 1.0)
			])
		else:
			obs.append_array([1.0, 1.0, 1.0])

	# --------------------------------------------------------
	# 3. DYNAMIC OBSTACLES
	# --------------------------------------------------------

	var obstacles: Array = _get_obstacles()

	obstacles.sort_custom(
		func(a: Node3D, b: Node3D) -> bool:
			return (
				pos.distance_squared_to(a.global_position)
				< pos.distance_squared_to(b.global_position)
			)
	)

	var nearest_obstacle_dist: float = INF
	var nearest_closing_speed: float = 0.0

	var tracked_obstacle_distances: Array[float] = []

	for i in range(max_tracked_obstacles):
		if i < obstacles.size():
			var obstacle: Node3D = obstacles[i]

			var delta_pos: Vector3 = obstacle.global_position - pos
			var distance: float = delta_pos.length()

			var obstacle_velocity: Vector3 = _extract_velocity(obstacle)
			var relative_velocity: Vector3 = obstacle_velocity - vel

			var closing_speed: float = 0.0

			if distance > 0.001:
				closing_speed = -(
					delta_pos.dot(relative_velocity) / distance
				)

			var cpa_distance: float = _calculate_cpa_distance(
				delta_pos,
				relative_velocity,
				prediction_horizon_seconds
			)

			if i == 0:
				nearest_obstacle_dist = distance
				nearest_closing_speed = closing_speed

			tracked_obstacle_distances.append(distance)

			var relative_pos: Vector3 = (
				delta_pos / maxf(max_distance_reference, 0.001)
			)

			var relative_vel: Vector3 = (
				relative_velocity / maxf(max_velocity_reference, 0.001)
			)

			obs.append_array([
				_noisy(relative_pos.x, range_noise_std, -1.0, 1.0),
				_noisy(relative_pos.y, range_noise_std, -1.0, 1.0),
				_noisy(relative_pos.z, range_noise_std, -1.0, 1.0),

				_noisy(relative_vel.x, velocity_noise_std, -1.0, 1.0),
				_noisy(relative_vel.y, velocity_noise_std, -1.0, 1.0),
				_noisy(relative_vel.z, velocity_noise_std, -1.0, 1.0),

				_noisy(
					closing_speed / maxf(max_velocity_reference * 2.0, 0.001),
					velocity_noise_std,
					-1.0,
					1.0
				),

				_noisy(
					cpa_distance / maxf(max_distance_reference, 0.001),
					range_noise_std,
					0.0,
					1.0
				)
			])

		else:
			tracked_obstacle_distances.append(INF)

			obs.append_array([
				1.0, 1.0, 1.0,
				0.0, 0.0, 0.0,
				0.0, 1.0
			])

	_current_obstacle_distances = tracked_obstacle_distances

	# --------------------------------------------------------
	# 4. TEAMMATES: CURRENT STATE
	# --------------------------------------------------------

	var teammates: Array = _get_teammates()

	teammates.sort_custom(
		func(a: Node3D, b: Node3D) -> bool:
			return (
				pos.distance_squared_to(a.global_position)
				< pos.distance_squared_to(b.global_position)
			)
	)

	for i in range(max_tracked_teammates):
		if i < teammates.size():
			var teammate: Node3D = teammates[i]

			var delta_pos: Vector3 = teammate.global_position - pos
			var distance: float = delta_pos.length()

			var teammate_velocity: Vector3 = _get_node_velocity(teammate)
			var relative_velocity: Vector3 = teammate_velocity - vel

			var closing_speed: float = 0.0

			if distance > 0.001:
				closing_speed = -(
					delta_pos.dot(relative_velocity) / distance
				)

			var cpa_distance: float = _calculate_cpa_distance(
				delta_pos,
				relative_velocity,
				prediction_horizon_seconds
			)

			var relative_pos: Vector3 = (
				delta_pos / maxf(max_distance_reference, 0.001)
			)

			var norm_relative_vel: Vector3 = (
				relative_velocity / maxf(max_velocity_reference, 0.001)
			)

			obs.append_array([
				_noisy(relative_pos.x, range_noise_std, -1.0, 1.0),
				_noisy(relative_pos.y, range_noise_std, -1.0, 1.0),
				_noisy(relative_pos.z, range_noise_std, -1.0, 1.0),

				_noisy(norm_relative_vel.x, velocity_noise_std, -1.0, 1.0),
				_noisy(norm_relative_vel.y, velocity_noise_std, -1.0, 1.0),
				_noisy(norm_relative_vel.z, velocity_noise_std, -1.0, 1.0),

				_noisy(
					closing_speed / maxf(max_velocity_reference * 2.0, 0.001),
					velocity_noise_std,
					-1.0,
					1.0
				),

				_noisy(
					cpa_distance / maxf(max_distance_reference, 0.001),
					range_noise_std,
					0.0,
					1.0
				)
			])

		else:
			obs.append_array([
				1.0, 1.0, 1.0,
				0.0, 0.0, 0.0,
				0.0, 1.0
			])

	# --------------------------------------------------------
	# 5. STATIC GRID CLEARANCE
	# --------------------------------------------------------

	var current_grid: Vector3i = _get_current_grid_pos()

	for dir_idx in range(DIRECTIONS.size()):
		var target := _direction_sample(current_grid, dir_idx)

		var is_hazard := false

		if not grid_manager.is_within_bounds(target):
			is_hazard = true
		elif not grid_manager.is_cell_strictly_free(target):
			is_hazard = true
		elif grid_manager.trace_direct_cells(current_grid, target).is_empty():
			is_hazard = true

		obs.append(-1.0 if is_hazard else 1.0)

	# --------------------------------------------------------
	# 6. DYNAMIC CLEARANCE PER DIRECTION
	# --------------------------------------------------------

	var required_clearance := _get_adaptive_clearance(0, teammates)
	for dir_idx in range(DIRECTIONS.size()):
		var target := _direction_sample(current_grid, dir_idx)

		if target == current_grid:
			obs.append(1.0)
			continue
		if not grid_manager.is_within_bounds(target):
			obs.append(-1.0)
			continue

		var target_world: Vector3 = grid_manager.grid_to_world(target)
		var clearance := _evaluate_dynamic_clearance(pos, target_world, 0, obstacles, teammates)
		obs.append(clampf((clearance - required_clearance) / maxf(required_clearance, 0.001), -1.0, 1.0))

	# --------------------------------------------------------
	# 7. LOCAL MISSION STATE
	# --------------------------------------------------------

	for dir_idx in range(DIRECTIONS.size()):
		var target := _direction_sample(current_grid, dir_idx)

		if not grid_manager.is_cell_strictly_free(target):
			obs.append(-1.0)
		elif grid_manager.is_patrol():
			obs.append(1.0 - 2.0 * grid_manager.get_live_patrol_heat(target))
		else:
			obs.append(-1.0 if grid_manager.visited_cells.has(target) else 1.0)

	# --------------------------------------------------------
	# 8. PREDICTED TEAMMATE TRAJECTORIES
	# --------------------------------------------------------

	for i in range(max_tracked_teammates):
		if i < teammates.size():
			var teammate: Node3D = teammates[i]

			var team_pos: Vector3 = teammate.global_position
			var team_vel: Vector3 = _get_node_velocity(teammate)

			for step in range(mpc_prediction_horizon):
				var t: float = (
					float(step + 1)
					/ float(maxi(mpc_prediction_horizon, 1))
				) * mpc_prediction_seconds

				var predicted_pos: Vector3 = team_pos + team_vel * t

				var relative: Vector3 = (
					predicted_pos - pos
				) / maxf(max_distance_reference, 0.001)

				obs.append(
					_noisy(relative.x, range_noise_std, -1.0, 1.0)
				)
				obs.append(
					_noisy(relative.y, range_noise_std, -1.0, 1.0)
				)
				obs.append(
					_noisy(relative.z, range_noise_std, -1.0, 1.0)
				)

		else:
			for step in range(mpc_prediction_horizon):
				obs.append_array([1.0, 1.0, 1.0])

	# --------------------------------------------------------
	# UPDATE REWARD-SHAPING STATE
	# --------------------------------------------------------

	_current_nearest_obstacle_dist = (
		nearest_obstacle_dist
		if nearest_obstacle_dist != INF
		else max_distance_reference
	)

	_current_nearest_closing_speed = nearest_closing_speed

	if _prev_nearest_obstacle_dist < 0.0:
		_prev_nearest_obstacle_dist = _current_nearest_obstacle_dist

	if not centroids.is_empty():
		_current_frontier_dist = pos.distance_to(centroids[0])

		if _prev_frontier_dist < 0.0:
			_prev_frontier_dist = _current_frontier_dist
	else:
		_current_frontier_dist = -1.0

	if action_mode != "trajectory":
		var busy := _navigator_has_target() or executing_mpc_batch
		var target_offset := Vector3.ZERO
		var heading := -drone.global_basis.z.normalized()
		if is_instance_valid(navigator):
			heading = navigator.sensor_heading
			if _navigator_has_target():
				target_offset = (navigator.current_target_pos - pos) / (LOCAL_STEP_CELLS * grid_manager.cell_size)
		obs.append_array([1.0 if busy else 0.0, target_offset.x, target_offset.y, target_offset.z, heading.x, heading.y, heading.z])

	if action_mode == "bounded_routes":
		for index in range(_categorical_action_count()):
			var offset := Vector3(_direction_sample(current_grid, index) - current_grid) / ROUTE_STRIDE
			obs.append_array([offset.x, offset.y, offset.z])

	# Keep the observation shape stable.
	if obs.size() != expected_size:
		push_error(
			"Observation size mismatch: got %d, expected %d."
			% [obs.size(), expected_size]
		)

		if obs.size() > expected_size:
			obs.resize(expected_size)
		else:
			while obs.size() < expected_size:
				obs.append(0.0)

	return {
		"obs": obs,
		"_metrics": _terminal_snapshot
	}


# ============================================================
# DYNAMIC PREDICTION HELPERS
# ============================================================

func _extract_velocity(node: Node3D) -> Vector3:
	if not is_instance_valid(node):
		return Vector3.ZERO

	var tag: Node = node.get_node_or_null("ObstacleTag")

	if tag != null and _has_property(tag, "estimated_velocity"):
		var estimated = tag.get("estimated_velocity")

		if estimated is Vector3:
			return estimated

	return _get_node_velocity(node)


func _get_node_velocity(node: Node3D) -> Vector3:
	if not is_instance_valid(node):
		return Vector3.ZERO

	var nav := node.get_node_or_null("Navigator")
	if nav != null and nav.rl_mode:
		return nav.velocity

	if node is RigidBody3D:
		return (node as RigidBody3D).linear_velocity

	if _has_property(node, "velocity"):
		var velocity_value = node.get("velocity")

		if velocity_value is Vector3:
			return velocity_value

	return Vector3.ZERO


func _get_drone_velocity() -> Vector3:
	if not is_instance_valid(drone):
		return Vector3.ZERO

	return _get_node_velocity(drone)


func _calculate_cpa_distance(
	delta_pos: Vector3,
	relative_velocity: Vector3,
	horizon: float
) -> float:
	var velocity_squared: float = relative_velocity.length_squared()

	if velocity_squared < 0.001:
		return delta_pos.length()

	var t_cpa: float = (
		-delta_pos.dot(relative_velocity) / velocity_squared
	)

	var clamped_time: float = clampf(t_cpa, 0.0, horizon)

	return (
		delta_pos + relative_velocity * clamped_time
	).length()


# ============================================================
# REWARD
# ============================================================

func get_reward() -> float:
	if not is_instance_valid(grid_manager):
		return 0.0

	if grid_manager.is_patrol():
		return _get_patrol_reward()

	var failure_penalty := _get_failure_penalty()
	if failure_penalty > 0.0:
		return -failure_penalty

	# All drones receive the completion bonus, including those still in transit.
	var coverage: float = grid_manager.get_coverage_percentage()
	if coverage >= coverage_threshold and (
		not is_instance_valid(swarm_controller)
		or not swarm_controller.swarm_failed
		or swarm_controller.last_failure_reason == "Coverage Success [SUCCESS]"
	):
		if is_instance_valid(swarm_controller):
			swarm_controller.trigger_swarm_failure("Coverage Success [SUCCESS]", actions_taken)
		done = true
		needs_reset = true
		return completion_bonus

	if _invalid_move_penalized:
		_invalid_move_penalized = false
		reward = -invalid_move_penalty
		return reward

	# Reward is evaluated after the execution batch finishes.
	if is_instance_valid(navigator):
		if _navigator_has_target() or executing_mpc_batch:
			return 0.0

	if not is_instance_valid(drone):
		return 0.0

	var pos: Vector3 = drone.global_position
	var vel: Vector3 = _get_drone_velocity()
	var current_cell: Vector3i = _get_current_grid_pos()

	# 1. Revisit penalty.
	var revisit_total: float = 0.0

	if recent_positions.has(current_cell):
		revisit_total = (
			revisit_penalty
			* float(recent_positions.count(current_cell))
		)

	recent_positions.append(current_cell)

	if recent_positions.size() > MAX_RECENT_POSITIONS:
		recent_positions.pop_front()

	# 2. Coverage and newly discovered voxels.
	var current_voxels: int = grid_manager.visited_cells.size()

	var new_voxels: int = maxi(
		0,
		current_voxels - previous_discovered_voxels
	)

	reward = (
		float(new_voxels) * voxel_reward_weight
		- time_step_penalty
		- revisit_total
	)

	if _waypoint_aborted_due_to_hazard:
		_waypoint_aborted_due_to_hazard = false
		reward -= dangerous_action_penalty

	# 3. Frontier shaping.
	if _prev_frontier_dist >= 0.0 and _current_frontier_dist >= 0.0:
		var progress: float = clampf(
			_prev_frontier_dist - _current_frontier_dist,
			-1.0,
			1.0
		)

		reward += progress * frontier_shaping_weight

	_prev_frontier_dist = _current_frontier_dist

	# 4. Dynamic obstacle proximity.
	var proximity_penalty: float = 0.0

	for distance in _current_obstacle_distances:
		if distance < obstacle_danger_radius:
			var closeness: float = clampf(
				1.0 - distance / maxf(obstacle_danger_radius, 0.001),
				0.0,
				1.0
			)

			proximity_penalty += closeness * closeness

	reward -= proximity_penalty * obstacle_proximity_weight

	# Closing-speed penalty.
	if (
		_current_nearest_obstacle_dist < obstacle_danger_radius
		and _current_nearest_closing_speed > 0.0
	):
		var danger: float = 1.0 - (
			_current_nearest_obstacle_dist
			/ maxf(obstacle_danger_radius, 0.001)
		)

		var closing: float = clampf(
			_current_nearest_closing_speed
			/ maxf(max_velocity_reference, 0.001),
			0.0,
			1.5
		)

		reward -= (
			danger
			* closing
			* obstacle_closing_penalty_weight
		)

	# Obstacle-distance shaping.
	if _prev_nearest_obstacle_dist >= 0.0:
		var obstacle_progress: float = clampf(
			_current_nearest_obstacle_dist
			- _prev_nearest_obstacle_dist,
			-1.0,
			1.0
		)

		reward += obstacle_progress * obstacle_shaping_weight

	_prev_nearest_obstacle_dist = _current_nearest_obstacle_dist

	# 5. Transit near misses.
	if _transit_min_obstacle_dist < critical_obstacle_radius:
		var severity: float = clampf(
			1.0 - (
				_transit_min_obstacle_dist
				/ maxf(critical_obstacle_radius, 0.001)
			),
			0.0,
			1.0
		)

		reward -= (
			severity * severity * transit_near_miss_weight
		)

	_transit_min_obstacle_dist = INF

	# 6. Teammate proximity, closing speed and dispersion.
	var team_proximity_penalty: float = 0.0

	for teammate in _get_teammates():
		var distance: float = pos.distance_to(teammate.global_position)

		if distance < teammate_danger_radius:
			var closeness: float = clampf(
				1.0 - distance / maxf(teammate_danger_radius, 0.001),
				0.0,
				1.0
			)

			team_proximity_penalty += closeness * closeness

			var relative_velocity: Vector3 = (
				_get_node_velocity(teammate) - vel
			)

			var to_team: Vector3 = teammate.global_position - pos

			var closing_speed: float = -(
				to_team.dot(relative_velocity)
				/ maxf(distance, 0.001)
			)

			if closing_speed > 0.0:
				var closing_factor: float = clampf(
					closing_speed
					/ maxf(max_velocity_reference, 0.001),
					0.0,
					1.5
				)

				reward -= (
					closeness
					* closing_factor
					* teammate_closing_penalty_weight
				)

		elif distance < teammate_danger_radius * 2.0:
			reward += swarm_dispersion_bonus_weight * 0.1

	reward -= team_proximity_penalty * teammate_proximity_weight

	previous_discovered_voxels = current_voxels

	return reward


func _get_patrol_reward() -> float:
	var heat = grid_manager.patrol_heat
	var drone_heat_gain: float = heat.get_drone_heat_gain(drone.drone_id)
	var heat_reward := patrol_heat_reward_weight * (float(heat.score_integral) - _previous_heat_integral)
	var new_heat_reward := patrol_team_gain_reward_weight * (float(heat.team_heat_gain) - _previous_team_heat_gain)
	new_heat_reward += patrol_drone_gain_reward_weight * (drone_heat_gain - _previous_drone_heat_gain)
	new_heat_reward += patrol_revisit_reward_weight * (int(heat.revisit_events) - _previous_revisit_events)
	heat_reward += new_heat_reward / maxi(1, grid_manager.total_traversable_cells)
	_previous_heat_integral = heat.score_integral
	_previous_team_heat_gain = heat.team_heat_gain
	_previous_drone_heat_gain = drone_heat_gain
	_previous_revisit_events = heat.revisit_events
	if _invalid_move_penalized:
		_invalid_move_penalized = false
		heat_reward -= patrol_invalid_move_penalty
	if _waypoint_aborted_due_to_hazard:
		_waypoint_aborted_due_to_hazard = false
		heat_reward -= dangerous_action_penalty

	return heat_reward - _get_failure_penalty()


func _get_failure_penalty() -> float:
	# A single drone may report a failure that ends the whole episode.
	var reason: String = swarm_controller.last_failure_reason if is_instance_valid(swarm_controller) else ""
	if reason.begins_with("NFZ Violation") or (reason.is_empty() and violated):
		return nfz_violation_penalty
	if reason.begins_with("Obstacle Collision") or (reason.is_empty() and hit_obstacle):
		return obstacle_collision_penalty
	if reason.begins_with("Teammate Collision") or (reason.is_empty() and hit_teammate):
		return teammate_collision_penalty
	if reason.begins_with("Battery Depleted") or (reason.is_empty() and battery_depleted):
		return battery_depletion_penalty
	return 0.0


# ============================================================
# TERMINATION
# ============================================================

func get_done() -> bool:
	if needs_reset:
		return true

	if actions_taken >= max_episode_steps and not executing_mpc_batch and not _navigator_has_target():
		if is_instance_valid(swarm_controller):
			swarm_controller.trigger_swarm_failure(
				"Max Steps Reached (%d)" % max_episode_steps,
				actions_taken
			)

		_snapshot_terminal_stats()
		done = true
		needs_reset = true
		return true

	if (
		is_instance_valid(swarm_controller)
		and swarm_controller.get("swarm_failed")
	):
		_snapshot_terminal_stats()
		done = true
		needs_reset = true
		return true

	if violated or hit_obstacle or hit_teammate or battery_depleted:
		_snapshot_terminal_stats()
		done = true
		needs_reset = true
		return true

	if is_instance_valid(grid_manager):
		if not grid_manager.is_patrol() and grid_manager.get_coverage_percentage() >= coverage_threshold:
			_snapshot_terminal_stats()
			done = true
			needs_reset = true
			return true

	return done


func _snapshot_terminal_stats() -> void:
	var coverage: float = 0.0

	if is_instance_valid(grid_manager):
		coverage = grid_manager.get_coverage_percentage()

	var reason: String = ""

	if (
		is_instance_valid(swarm_controller)
		and _has_property(swarm_controller, "last_failure_reason")
	):
		reason = str(swarm_controller.get("last_failure_reason"))

	var success: bool = is_instance_valid(grid_manager) and not grid_manager.is_patrol() and coverage >= coverage_threshold and (reason.is_empty() or reason == "Coverage Success [SUCCESS]")

	var swarm_obs: bool = hit_obstacle or ("Obstacle" in reason)
	var swarm_nfz: bool = violated or ("NFZ" in reason)
	var swarm_team: bool = hit_teammate or ("Teammate" in reason)
	var swarm_battery: bool = battery_depleted or ("Battery" in reason)

	_terminal_snapshot = [
		float(coverage),
		1.0 if success else 0.0,
		1.0 if swarm_obs else 0.0,
		1.0 if swarm_nfz else 0.0,
		1.0 if swarm_team else 0.0,
		1.0 if swarm_battery else 0.0
	]


func get_terminal_info() -> Dictionary:
	_snapshot_terminal_stats()
	return {
		"termination_reason": swarm_controller.last_failure_reason if is_instance_valid(swarm_controller) else "",
		"coverage_pct": _terminal_snapshot[0],
		"is_success": _terminal_snapshot[1] > 0.0,
		"hit_obstacle": _terminal_snapshot[2] > 0.0,
		"hit_nfz": _terminal_snapshot[3] > 0.0,
		"hit_teammate": _terminal_snapshot[4] > 0.0,
		"battery_depleted": _terminal_snapshot[5] > 0.0,
		"patrol_heat_pct": grid_manager.patrol_heat.heat_percent,
		"patrol_heat_score": grid_manager.patrol_heat.total_heat,
		"patrol_mean_heat_pct": 100.0 * grid_manager.patrol_heat.score_integral / maxf(grid_manager.patrol_heat.elapsed, 0.001),
		"patrol_mean_cold_pct": grid_manager.patrol_heat.mean_cold_percent() if grid_manager.is_patrol() else 0.0,
		"patrol_team_heat_gain": grid_manager.patrol_heat.team_heat_gain,
		"patrol_drone_heat_gain": grid_manager.patrol_heat.get_drone_heat_gain(drone.drone_id),
		"patrol_revisit_events": grid_manager.patrol_heat.revisit_events,
		"patrol_revisited_pct": grid_manager.patrol_heat.revisited_percent(grid_manager.total_traversable_cells),
		"busy_action_pct": 100.0 * _busy_policy_actions / maxi(1, _policy_decisions),
		"policy_decisions": _policy_decisions,
		"busy_actions": _busy_policy_actions,
		"started_moves": _started_moves,
		"hold_actions": _hold_actions,
		"hold_action_pct": 100.0 * _hold_actions / maxi(1, _policy_decisions),
		"started_move_pct": 100.0 * _started_moves / maxi(1, _policy_decisions),
		"rejected_moves": _rejected_moves,
		"static_rejections": _static_rejections,
		"dynamic_rejections": _dynamic_rejections,
		"safety_aborts": _safety_aborts,
	}

func get_run_settings() -> Dictionary:
	var scene := get_tree().current_scene
	var sync := scene.get_node("Sync")
	return {
		"godot_version": Engine.get_version_info()["string"],
		"mission": grid_manager.mission,
		"sensor_shape": grid_manager.effective_sensor_shape(),
		"sensor_radius": grid_manager.sensor_radius,
		"cone_length_voxels": grid_manager.cone_length_voxels,
		"cone_fov_degrees": grid_manager.cone_fov_degrees,
		"heat_decay_seconds": grid_manager.heat_decay_seconds,
		"heat_distance_falloff": grid_manager.heat_distance_falloff,
		"heat_sample_seconds": grid_manager.heat_sample_seconds,
		"patrol_heat_reward_weight": patrol_heat_reward_weight,
		"patrol_team_gain_reward_weight": patrol_team_gain_reward_weight,
		"patrol_drone_gain_reward_weight": patrol_drone_gain_reward_weight,
		"patrol_revisit_reward_weight": patrol_revisit_reward_weight,
		"patrol_revisit_seconds": grid_manager.patrol_heat.revisit_seconds,
		"directional_obs_offset": 8 + max_tracked_frontiers * 3 + max_tracked_nfz * 3 + max_tracked_obstacles * 8 + max_tracked_teammates * 8,
		"route_stride_cells": ROUTE_STRIDE,
		"patrol_invalid_move_penalty": patrol_invalid_move_penalty,
		"nfz_violation_penalty": nfz_violation_penalty,
		"nfz_training": "penalize" if penalize_nfz_entry_in_simulation else "block",
		"obstacle_collision_penalty": obstacle_collision_penalty,
		"teammate_collision_penalty": teammate_collision_penalty,
		"grid_size": Array([grid_manager.grid_size.x, grid_manager.grid_size.y, grid_manager.grid_size.z]),
		"initial_free_voxels": grid_manager.total_traversable_cells,
		"cell_size": grid_manager.cell_size,
		"coverage_threshold": coverage_threshold,
		"voxel_reward_weight": voxel_reward_weight,
		"battery_seconds": drone.max_battery,
		"flight_speed": navigator.flight_speed,
		"scenario": sync.args.get("scenario", "standard"),
		"world_seed": sync.args.get("env_seed", "1").to_int(),
		"max_episode_timesteps": sync.max_episode_timesteps,
		"macro_actions": sync.macro_actions,
		"shared_episode": sync.shared_episode,
		"max_accepted_actions_per_drone": max_episode_steps,
		"action_repeat": sync.action_repeat,
		"physics_ticks_per_second": Engine.physics_ticks_per_second,
		"simulation_speed": Engine.time_scale,
		"action_mode": action_mode,
		"local_step_cells": LOCAL_STEP_CELLS if action_mode == "local_step" else 0,
		"discrete_step_cells": grid_manager.octree_step_size if action_mode == "discrete" else 0,
		"obstacles": obstacle_spawner.spawn_count,
		"no_fly_zones": nfz_manager.num_zones,
		"trajectory_waypoints": mpc_prediction_horizon,
		"trajectory_execution_waypoints": mpc_execution_steps,
	}


# ============================================================
# RESET
# ============================================================

func reset() -> void:
	super.reset()

	needs_reset = false
	done = false

	violated = false
	hit_obstacle = false
	hit_teammate = false
	battery_depleted = false

	_invalid_move_penalized = false
	_waypoint_aborted_due_to_hazard = false

	actions_taken = 0
	_policy_decisions = 0
	_busy_policy_actions = 0
	_rejected_moves = 0
	_static_rejections = 0
	_dynamic_rejections = 0
	_hold_actions = 0
	_started_moves = 0
	_safety_aborts = 0
	previous_coverage = 0.0
	_previous_heat_integral = 0.0
	_previous_team_heat_gain = 0.0
	_previous_drone_heat_gain = 0.0
	_previous_revisit_events = 0
	previous_discovered_voxels = 0

	_cached_nfz_nodes.clear()
	cached_centroids.clear()

	_signals_connected = false

	_prev_frontier_dist = -1.0
	_current_frontier_dist = -1.0

	_prev_nearest_obstacle_dist = -1.0
	_current_nearest_obstacle_dist = -1.0
	_current_nearest_closing_speed = 0.0

	_transit_min_obstacle_dist = INF
	_current_obstacle_distances.clear()

	recent_positions.clear()

	pending_waypoints.clear()
	pending_waypoint_index = 0
	executing_mpc_batch = false

	last_predicted_trajectory.clear()
	last_validated_horizon = 0
	last_minimum_clearance = INF

	# Only one controller should reset the shared world.
	# The controller attached to the drone with the lowest ID owns
	# the shared reset. The other controllers reset only their own state.
	if (
		is_instance_valid(swarm_controller)
		and swarm_controller.has_method("reset_environment")
		and _is_swarm_reset_owner()
	):
		swarm_controller.reset_environment()

	if not is_instance_valid(drone) or not is_instance_valid(navigator):
		_resolve_drone_and_navigator()

	if is_instance_valid(navigator):
		if navigator.has_method("reset_rl_stats"):
			navigator.reset_rl_stats()

	if is_instance_valid(drone):
		if drone.has_method("reset_battery"):
			drone.reset_battery()

	_connect_drone_signals()


func _is_swarm_reset_owner() -> bool:
	if not is_instance_valid(drone):
		return false

	var drones: Array = get_tree().get_nodes_in_group("drones")

	if drones.is_empty():
		return true

	var lowest_id: int = 2147483647
	var lowest_drone: Node = null

	for drone_node in drones:
		if not is_instance_valid(drone_node):
			continue

		var drone_id: int = (
			int(drone_node.get("drone_id"))
			if _has_property(drone_node, "drone_id")
			else drone_node.get_instance_id()
		)

		if drone_id < lowest_id:
			lowest_id = drone_id
			lowest_drone = drone_node

	return lowest_drone == drone


func set_done_false() -> void:
	done = false


# ============================================================
# NFZ UTILITIES
# ============================================================

func _get_nfz_nodes() -> Array:
	_cached_nfz_nodes = _cached_nfz_nodes.filter(
		func(n: Node) -> bool:
			return (
				is_instance_valid(n)
				and not n.is_queued_for_deletion()
			)
	)

	if not _cached_nfz_nodes.is_empty():
		return _cached_nfz_nodes

	var found: Array = []

	var root: Node = get_tree().current_scene if get_tree() else null

	if is_instance_valid(root):
		_get_nfz_nodes_recursive(root, found)

	_cached_nfz_nodes = found

	return _cached_nfz_nodes


func _get_nfz_nodes_recursive(node: Node, found: Array) -> void:
	if not is_instance_valid(node) or node.is_queued_for_deletion():
		return

	if node is NoFlyZone:
		found.append(node)

	for child in node.get_children():
		_get_nfz_nodes_recursive(child, found)


func _is_inside_any_nfz(pos: Vector3) -> bool:
	for zone in _get_nfz_nodes():
		if zone.contains_position(pos):
			return true
	return false


func _get_relative_vector_to_nfz_aabb(pos: Vector3, zone: NoFlyZone) -> Vector3:
	var points := zone.polygon
	if points.is_empty():
		return Vector3(999.0, 999.0, 999.0)

	var min_x: float = points[0].x
	var max_x: float = points[0].x
	var min_z: float = points[0].y
	var max_z: float = points[0].y

	for point in points:
		min_x = minf(min_x, point.x)
		max_x = maxf(max_x, point.x)
		min_z = minf(min_z, point.y)
		max_z = maxf(max_z, point.y)

	var closest := Vector3(
		clampf(pos.x, min_x, max_x),
		clampf(
			pos.y,
			zone.min_altitude,
			zone.max_altitude
		),
		clampf(pos.z, min_z, max_z)
	)

	return closest - pos


# ============================================================
# GENERAL UTILITIES
# ============================================================

func _get_obstacles() -> Array:
	if not get_tree():
		return []

	return get_tree().get_nodes_in_group("obstacles").filter(
		func(node) -> bool:
			return (
				is_instance_valid(node)
				and not node.is_queued_for_deletion()
				and node is Node3D
			)
	)


func _get_teammates() -> Array:
	if not get_tree():
		return []

	return get_tree().get_nodes_in_group("drones").filter(
		func(node) -> bool:
			return (
				is_instance_valid(node)
				and node != drone
				and not node.is_queued_for_deletion()
				and node is Node3D
			)
	)


func _get_battery_ratio() -> float:
	if not is_instance_valid(drone):
		return 1.0

	if drone.has_method("get_battery_ratio"):
		return clampf(
			float(drone.get_battery_ratio()),
			0.0,
			1.0
		)

	if (
		_has_property(drone, "current_battery")
		and _has_property(drone, "max_battery")
	):
		var current_battery: float = float(
			drone.get("current_battery")
		)

		var max_battery: float = float(
			drone.get("max_battery")
		)

		return clampf(
			current_battery / maxf(max_battery, 1.0),
			0.0,
			1.0
		)

	return 1.0


func _gaussian_noise(std: float) -> float:
	var u1: float = maxf(randf(), 1e-7)
	var u2: float = randf()

	return (
		std
		* sqrt(-2.0 * log(u1))
		* cos(TAU * u2)
	)


func _noisy(
	value: float,
	std: float,
	min_value: float = -1.0,
	max_value: float = 1.0
) -> float:
	if not obs_noise or std <= 0.0:
		return clampf(value, min_value, max_value)

	return clampf(
		value + _gaussian_noise(std),
		min_value,
		max_value
	)
