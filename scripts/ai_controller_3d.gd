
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
var _decision_ticks := 1
const LOCAL_STEP_CELLS := 2
var action_mode := "trajectory"
var graph_observations := false

@export var mpc_prediction_seconds: float = 2.5
@export var mpc_base_clearance: float = 0.65
@export var mpc_max_clearance: float = 1.25
@export var mpc_dynamic_prediction_samples: int = 4

@export var adaptive_horizon_enabled: bool = true
@export var reject_unsafe_first_execution_batch: bool = false

var pending_waypoints: Array[Vector3i] = []
var pending_waypoint_index: int = 0
var executing_mpc_batch: bool = false

# Only accepted proposals are published. The first entry stays visible during flight.
var published_plan: Array[Vector3i] = []
var _plan_origin := Vector3i.ZERO
var plan_cursor := 0
var committed_count := 0
var _plan_cost := 0.0
@export var trajectory_plan_cost_weight := 0.01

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

@export var critical_obstacle_radius: float = 1.5
@export var critical_teammate_radius: float = 1.0
@export var obstacle_danger_radius: float = 4.0
@export var teammate_danger_radius: float = 3.0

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

	if is_instance_valid(grid_manager) and grid_manager.is_route_mission():
		original_size += 12
	if action_mode == "trajectory":
		# Each plan entry is XYZ plus status. Also include heading/busy and six boundary distances.
		return original_size + (max_tracked_teammates + 1) * mpc_prediction_horizon * 4 + 7 + 12 + 6 + (max_tracked_teammates if graph_observations else 0)

	var teammate_prediction_size: int = (
		max_tracked_teammates
		* mpc_prediction_horizon
		* 3
	)

	var route_features := 3 * _categorical_action_count() if action_mode == "bounded_routes" else 0
	if action_mode == "adjacent26":
		route_features = 27
	return original_size + teammate_prediction_size + 7 + route_features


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
@export var coverage_reward_total: float = -1.0
@export var patrol_heat_reward_weight: float = 150.0
@export var patrol_team_gain_reward_weight: float = 200.0
@export var patrol_drone_gain_reward_weight: float = 450.0
@export var patrol_revisit_reward_weight: float = 300.0
@export var patrol_invalid_move_penalty: float = 0.05
var _previous_heat_integral := 0.0
var _previous_team_heat_gain := 0.0
var _previous_drone_heat_gain := 0.0
var _previous_revisit_events := 0
## Coverage cost per sync tick is coefficient times elapsed ticks.
@export var coverage_time_coefficient: float = 0.00005
## Maximum extra reward for completing coverage immediately.
@export var coverage_speed_bonus: float = 2000.0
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
var _coverage_elapsed_steps := 0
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

var _frontier_target := Vector3.INF
var _decision_origin := Vector3.ZERO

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
const ADJACENT_CORNERS: Array[Vector3i] = [
	Vector3i(1, 1, 1), Vector3i(1, 1, -1), Vector3i(1, -1, 1), Vector3i(1, -1, -1),
	Vector3i(-1, 1, 1), Vector3i(-1, 1, -1), Vector3i(-1, -1, 1), Vector3i(-1, -1, -1),
]

func _adjacent_offset(index: int) -> Vector3i:
	if index < DIRECTIONS.size():
		return DIRECTIONS[index]
	index -= DIRECTIONS.size()
	if index < ROUTE_DIAGONALS.size():
		return ROUTE_DIAGONALS[index]
	return ADJACENT_CORNERS[index - ROUTE_DIAGONALS.size()]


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

	if is_instance_valid(navigator) and not navigator.navigation_cancelled.is_connected(_on_navigation_cancelled):
		navigator.navigation_cancelled.connect(_on_navigation_cancelled)

	if drone.has_signal("collided"):
		if not drone.is_connected("collided", _on_drone_collided):
			drone.connect("collided", _on_drone_collided)

		_signals_connected = true


func _on_drone_collided(collider: Node) -> void:
	if done or violated or hit_obstacle or hit_teammate or battery_depleted:
		return

	if not is_instance_valid(collider):
		return

	if is_instance_valid(swarm_controller) and swarm_controller.has_method("record_collision"):
		var peer_id: int = collider.drone_id if collider is Drone else -1
		swarm_controller.record_collision(drone.last_collision_source if "last_collision_source" in drone else "contact", drone.drone_id, peer_id)
	if collider.is_in_group("drones") or collider is Drone:
		if not enable_teammate_collision:
			return

		hit_teammate = true
		# Both participants in a drone-to-drone collision are affected,
		# even if only one bumper reports the overlap before the reset.
		var peer := collider.get_node_or_null("AIController3D")
		if is_instance_valid(peer):
			peer.set("hit_teammate", true)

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

			if clearance < critical_obstacle_radius and (flight_vector.dot(drone_pos - obstacle_pos) <= 0.0 or drone_pos.distance_to(obstacle_pos) >= critical_obstacle_radius):
				should_abort = true
				break

	# Teammate safety.
	if not should_abort and enable_teammate_collision and adjacent_safety != "enforce":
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

			if clearance < critical_teammate_radius and (flight_vector.dot(drone_pos - team_pos) <= 0.0 or drone_pos.distance_to(team_pos) >= critical_teammate_radius):
				should_abort = true
				break

	if should_abort:
		navigator.cancel_current_target(true)


func _on_navigation_cancelled(blocked: bool) -> void:
	pending_waypoints.clear()
	pending_waypoint_index = 0
	executing_mpc_batch = false
	_clear_plan()
	if blocked:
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
	if action_mode == "trajectory":
		var steps := {}
		for i in range(mpc_prediction_horizon):
			steps["step_%02d" % i] = {"action_type": "discrete", "size": 6}
		return steps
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
	if action_mode == "adjacent26":
		return 27
	if action_mode == "bounded_routes":
		return DIRECTIONS.size() + ROUTE_DIAGONALS.size()
	return DIRECTIONS.size() if action_mode == "discrete" else 0

func configure_actions(mode: String, prediction_horizon: int, execution_steps: int, decision_ticks: int) -> void:
	_clear_plan()
	_decision_ticks = maxi(1, decision_ticks)
	action_mode = mode if mode in ["local_step", "discrete", "bounded_routes", "adjacent26"] else "trajectory"
	if action_mode in ["trajectory", "bounded_routes"]:
		mpc_prediction_horizon = maxi(1, prediction_horizon)
		mpc_execution_steps = clampi(execution_steps, 1, mpc_prediction_horizon)
	else:
		mpc_prediction_horizon = 1
		mpc_execution_steps = 1
		var simulated_tick := Engine.time_scale / Engine.physics_ticks_per_second
		mpc_prediction_seconds = _decision_ticks * simulated_tick


# ============================================================
# MPC ACTION PARSING
# ============================================================

func is_ready_for_decision() -> bool:
	return not done and not needs_reset and not executing_mpc_batch and not _navigator_has_target()


var adjacent_safety := "legacy"
var joint_wait := false
var joint_denials := 0
var joint_denial_streak := 0
var joint_max_denial_streak := 0

# Read-only proposal. The normal controller remains responsible for committing it.
func adjacent_proposal(action) -> Dictionary:
	var values := _extract_action_values(action)
	var start: Vector3 = drone.global_position
	if values.size() != 1 or values[0] != floor(values[0]) or values[0] < 0 or values[0] > 26:
		return {"valid": false, "start": start, "values": values, "reason": "malformed"}
	var index := int(values[0])
	var cell := _get_current_grid_pos()
	var target := cell + _adjacent_offset(index)
	if target == cell:
		return {"valid": true, "hold": true, "start": start, "values": values, "reason": "hold"}
	if grid_manager.trace_direct_cells(cell, target, penalize_nfz_entry_in_simulation).is_empty():
		return {"valid": false, "start": start, "values": values, "reason": "static"}
	var end: Vector3 = grid_manager.grid_to_world(target)
	var obstacle_margin := _evaluate_dynamic_clearance(start, end, 0, _get_obstacles(), [])
	var legacy_margin := _evaluate_dynamic_clearance(start, end, 0, _get_obstacles(), _get_teammates())
	return {"valid": obstacle_margin.y >= 0.0, "hold": false, "start": start,
		"end": end, "legacy_valid": legacy_margin.y >= 0.0, "values": values,
		"reason": "move" if obstacle_margin.y >= 0.0 else "obstacle"}

func set_action(action, decoded_values = null) -> void:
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

	if not grid_manager.is_patrol() and not grid_manager.is_route_mission():
		# Compare the two ends of this move against the same observed goal,
		# even if the scan at arrival has already retired that frontier.
		_decision_origin = drone.global_position
		_frontier_target = cached_centroids[0] if not cached_centroids.is_empty() else Vector3.INF
		_prev_nearest_obstacle_dist = _current_nearest_obstacle_dist
		_transit_min_obstacle_dist = INF

	if joint_wait and adjacent_safety == "enforce":
		joint_denials += 1
		joint_denial_streak += 1
		joint_max_denial_streak = maxi(joint_max_denial_streak, joint_denial_streak)
		return
	if action_mode == "trajectory":
		var proposal := _decode_trajectory(action)
		if proposal.is_empty():
			_reject_move()
			return
		_plan_and_execute_mpc_trajectory(proposal)
		return

	var values: Array[float] = []
	if decoded_values == null:
		values = _extract_action_values(action)
	else:
		values.assign(decoded_values)
	var action_count := _categorical_action_count()
	var mpc_action_size := 1 if action_count > 0 else 3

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
		if action_mode == "adjacent26":
			predicted_points = [cell + _adjacent_offset(index)]
		elif action_mode == "bounded_routes":
			predicted_points = _bounded_route(cell, index, mpc_prediction_horizon)
		else:
			predicted_points = [_direction_sample(cell, index)]
	else:
		var offset := Vector3(values[0], values[1], values[2]).clamp(-Vector3.ONE, Vector3.ONE)
		predicted_points = [_get_current_grid_pos() + Vector3i((offset * LOCAL_STEP_CELLS).round())]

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


func _clear_plan() -> void:
	published_plan.clear()
	plan_cursor = 0
	committed_count = 0


func _decode_trajectory(action) -> Array[Vector3i]:
	var result: Array[Vector3i] = []
	var cell := _get_current_grid_pos()
	for i in range(mpc_prediction_horizon):
		if i < committed_count:
			cell = published_plan[plan_cursor + i]
		else:
			var token = action.get("step_%02d" % i) if action is Dictionary else null
			if not (token is int or token is float) or not is_finite(float(token)):
				return []
			if token != int(token) or token < 0 or token >= 6:
				return []
			cell += DIRECTIONS[int(token)]
		if not grid_manager.is_within_bounds(cell):
			return []
		result.append(cell)
	return result


func _publish_plan(points: Array[Vector3i]) -> void:
	_plan_origin = _get_current_grid_pos()
	published_plan = points.duplicate()
	plan_cursor = 0
	committed_count = mpc_execution_steps
	# Small, bounded cost for blocked or immediately reversed tentative steps.
	# Mission credit still comes exclusively from actual sensor measurements.
	var defects := 0
	for i in range(committed_count, points.size()):
		var previous := points[i - 2] if i >= 2 else _get_current_grid_pos()
		if points[i] == previous or not grid_manager.is_cell_strictly_free(points[i]):
			defects += 1
	_plan_cost = trajectory_plan_cost_weight * defects / maxi(1, points.size() - committed_count)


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
	var teammates := [] if adjacent_safety == "enforce" and action_mode == "adjacent26" else _get_teammates()

	var rolling := action_mode == "trajectory"
	var check_count := mpc_execution_steps if rolling else predicted_points.size()
	for i in range(check_count):
		var candidate: Vector3i = predicted_points[i]

		if candidate == previous_coord:
			continue
		requested_movement = true

		if grid_manager.trace_direct_cells(previous_coord, candidate, penalize_nfz_entry_in_simulation).is_empty():
			rejection = "static"
			if rolling or adaptive_horizon_enabled:
				break

			_reject_move(rejection)
			return

		var candidate_world: Vector3 = grid_manager.grid_to_world(
			candidate
		)

		var clearance := _evaluate_dynamic_clearance(
			previous_world,
			candidate_world,
			i, obstacles, teammates
		)

		last_minimum_clearance = minf(last_minimum_clearance, clearance.x)
		if clearance.y < 0.0:
			rejection = "dynamic"
			if rolling or adaptive_horizon_enabled:
				break

			_reject_move(rejection)
			return

		validated_points.append(candidate)

		previous_coord = candidate
		previous_world = candidate_world

		last_validated_horizon = i + 1

	if rolling and validated_points.size() < mpc_execution_steps:
		# A bad extension can be retried. A newly unsafe commitment must be withdrawn.
		if validated_points.size() < committed_count:
			_clear_plan()
		_reject_move(rejection)
		return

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

	if rolling:
		execution_count = 1
	for i in range(execution_count):
		pending_waypoints.append(validated_points[i])

	executing_mpc_batch = true
	_dispatch_next_mpc_waypoint()
	if rolling and executing_mpc_batch:
		_publish_plan(predicted_points)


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
		if action_mode == "trajectory" and not published_plan.is_empty():
			if published_plan[0] == _get_current_grid_pos():
				plan_cursor = 1
				committed_count -= 1
			else:
				_clear_plan()
		pending_waypoints.clear()
		pending_waypoint_index = 0
		executing_mpc_batch = false
		return

	var target: Vector3i = pending_waypoints[pending_waypoint_index]
	if not navigator.start_direct_segment(target, penalize_nfz_entry_in_simulation):
		_clear_plan()
		_reject_move("static")
		pending_waypoints.clear()
		pending_waypoint_index = 0
		executing_mpc_batch = false
		return

	if pending_waypoint_index == 0:
		actions_taken += 1
		_started_moves += 1
	pending_waypoint_index += 1


# ============================================================
# ADAPTIVE MPC CLEARANCE
# ============================================================

func required_clearance(step_index: int) -> float:
	var fraction := float(step_index + 1) / maxi(mpc_prediction_horizon, 1)
	return minf(mpc_base_clearance + fraction * 0.15, mpc_max_clearance)


var _clearance_frame := -1
var _clearance_states: Dictionary = {}
var _clearance_cache_enabled := false

func _evaluate_dynamic_clearance(
	drone_start: Vector3,
	drone_end: Vector3,
	trajectory_index: int,
	obstacles: Array,
	teammates: Array
) -> Vector2:
	# X is the closest absolute distance for diagnostics. Y is the smallest
	# signed margin relative to each hazard's own threshold, used by both
	# observations and the planner.
	var minimum := Vector2(INF, 1.0)
	var segment_seconds := mpc_prediction_seconds / maxi(mpc_prediction_horizon, 1)
	var segment_start_time := trajectory_index * segment_seconds
	if action_mode == "trajectory":
		var tick := Engine.time_scale / Engine.physics_ticks_per_second
		var seconds := float(grid_manager.cell_size) / maxf(navigator.flight_speed, 0.001)
		var travel_ticks := maxf(1.0, ceilf(seconds / tick))
		segment_seconds = travel_ticks * tick
		# After arrival the next committed edge waits for a decision tick.
		var stride := ceilf(travel_ticks / _decision_ticks) * _decision_ticks
		segment_start_time = trajectory_index * stride * tick

	var base := required_clearance(trajectory_index)
	var samples := maxi(1, mpc_dynamic_prediction_samples)
	var frame := Engine.get_physics_frames()
	if frame != _clearance_frame or not _clearance_cache_enabled:
		_clearance_frame = frame
		_clearance_states.clear()
	var own_velocity := _get_drone_velocity()
	for body: Node3D in obstacles + teammates:
		var id := body.get_instance_id()
		if not _clearance_states.has(id):
			_clearance_states[id] = [body.global_position, _extract_velocity(body)]
		var state: Array = _clearance_states[id]
		var body_position: Vector3 = state[0]
		var velocity: Vector3 = state[1]
		var required := base
		if teammates.has(body):
			var towards := drone.global_position.direction_to(body_position)
			var closing_speed := towards.dot(own_velocity - velocity)
			required = minf(base + clampf(closing_speed * 0.03, 0.0, 0.15), mpc_max_clearance)
		var closest := INF
		for sample in range(1, samples + 1):
			var fraction := float(sample) / samples
			var time := segment_start_time + segment_seconds * fraction
			var separation := drone_start.lerp(drone_end, fraction) - (body_position + velocity * time)
			closest = minf(closest, separation.length())
		minimum.x = minf(minimum.x, closest)
		var margin := (closest - required) / maxf(required, 0.001)
		# Allow an already close drone to move away from a stationary hazard.
		if drone_start.distance_to(body_position) < required and velocity.is_zero_approx():
			var away := drone_end - drone_start
			if away.dot(drone_start - body_position) > 0.0:
				margin = maxf(margin, 0.0)
		minimum.y = minf(minimum.y, margin)
	return minimum


# ============================================================
# OBSERVATIONS
# ============================================================

func _direction_sample(cell: Vector3i, direction: int) -> Vector3i:
	if action_mode == "adjacent26":
		return cell + _adjacent_offset(direction)
	if action_mode == "trajectory":
		return cell + DIRECTIONS[direction]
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
	# Reuse hazard snapshots across the directional queries in this observation.
	_clearance_states.clear()
	_clearance_cache_enabled = true
	var vel: Vector3 = _get_drone_velocity()

	var grid_limits := Vector3(grid_manager.grid_size) * grid_manager.cell_size

	var norm_pos := Vector3(
		pos.x / maxf(grid_limits.x, 0.001),
		pos.y / maxf(grid_limits.y, 0.001),
		pos.z / maxf(grid_limits.z, 0.001)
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

	if grid_manager.coordinated_frontiers and not grid_manager.is_patrol() and not grid_manager.is_route_mission():
		var assigned: Vector3 = grid_manager.assigned_frontier(drone.drone_id)
		if assigned.is_finite():
			centroids.erase(assigned)
			centroids.push_front(assigned)
			if centroids.size() > max_tracked_frontiers:
				centroids.pop_back()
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
			if graph_observations and pos.distance_squared_to(a.global_position) == pos.distance_squared_to(b.global_position):
				return a.drone_id < b.drone_id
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
		obs.append(clearance.y)

	# --------------------------------------------------------
	# 7. LOCAL MISSION STATE
	# --------------------------------------------------------

	for dir_idx in range(DIRECTIONS.size()):
		var target := _direction_sample(current_grid, dir_idx)

		if not grid_manager.is_cell_strictly_free(target):
			obs.append(-1.0)
		elif grid_manager.is_patrol():
			obs.append(1.0 - 2.0 * grid_manager.get_live_patrol_heat(target))
		elif grid_manager.is_route_mission():
			obs.append(0.0)
		else:
			obs.append(-1.0 if grid_manager.visited_cells.has(target) else 1.0)

	# --------------------------------------------------------
	# 8. PREDICTED TEAMMATE TRAJECTORIES
	# --------------------------------------------------------

	if action_mode == "trajectory":
		for i in range(max_tracked_teammates):
			var peer = teammates[i].get_node_or_null("AIController3D") if i < teammates.size() else null
			for step in range(mpc_prediction_horizon):
				if peer != null and step < peer.published_plan.size():
					var relative: Vector3 = (grid_manager.grid_to_world(peer.published_plan[step]) - pos) / maxf(max_distance_reference, 0.001)
					relative = relative.clamp(-Vector3.ONE, Vector3.ONE)
					var status := 1.0 if step < peer.plan_cursor + peer.committed_count else -1.0
					if step < peer.plan_cursor:
						status = 0.5 # Already reached since the last publication.
					obs.append_array([relative.x, relative.y, relative.z, status])
				else:
					obs.append_array([0.0, 0.0, 0.0, 0.0])
	else:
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

	var busy := _navigator_has_target() or executing_mpc_batch
	var target_offset := Vector3.ZERO
	var heading := -drone.global_basis.z.normalized()
	if is_instance_valid(navigator):
		heading = navigator.sensor_heading
		if _navigator_has_target():
			target_offset = (navigator.current_target_pos - pos) / (LOCAL_STEP_CELLS * grid_manager.cell_size)
			target_offset = target_offset.clamp(-Vector3.ONE, Vector3.ONE)
	obs.append_array([1.0 if busy else 0.0, target_offset.x, target_offset.y, target_offset.z, heading.x, heading.y, heading.z])
	if grid_manager.is_route_mission():
		var mission = grid_manager.route_mission
		var values: Array = mission.observations[drone.drone_id] if mission else [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
		for i in range(12):
			var scale := max_distance_reference if i < 3 or i >= 9 else (max_velocity_reference if i < 6 else (12.0 if i == 7 else 1.0))
			obs.append(clampf(float(values[i]) / maxf(scale, 0.001), -1.0, 1.0))
	if action_mode == "trajectory":
		# The next free choice starts at the end of the retained commitment.
		var tip := published_plan[plan_cursor + committed_count - 1] if committed_count else current_grid
		for i in range(6):
			var neighbor := tip + DIRECTIONS[i]
			var free := grid_manager.is_cell_strictly_free(neighbor)
			var interest := 0.0
			if free:
				interest = 1.0 - grid_manager.get_live_patrol_heat(neighbor) if grid_manager.is_patrol() else float(not grid_manager.visited_cells.has(neighbor))
			if grid_manager.is_route_mission():
				interest = 0.0
			obs.append_array([1.0 if free else -1.0, interest])
		if graph_observations:
			for i in range(max_tracked_teammates):
				obs.append(1.0 if i < teammates.size() else 0.0)
		# Crossing the voxel face does not complete the first edge. Keep its
		# original anchor for both boundary distances and direction tokens.
		var cursor := _plan_origin if busy and not published_plan.is_empty() else current_grid
		for axis in range(3):
			obs.append(float(mini(grid_manager.grid_size[axis] - 1 - cursor[axis], mpc_prediction_horizon)) / mpc_prediction_horizon)
			obs.append(float(mini(cursor[axis], mpc_prediction_horizon)) / mpc_prediction_horizon)
		for i in range(mpc_prediction_horizon):
			if plan_cursor + i < published_plan.size():
				var direction := published_plan[plan_cursor + i] - cursor
				obs.append_array([direction.x, direction.y, direction.z, 1.0 if i < committed_count else -1.0])
				cursor = published_plan[plan_cursor + i]
			else:
				obs.append_array([0.0, 0.0, 0.0, 0.0])

	if action_mode == "bounded_routes":
		for index in range(_categorical_action_count()):
			var offset := Vector3(_direction_sample(current_grid, index) - current_grid) / ROUTE_STRIDE
			obs.append_array([offset.x, offset.y, offset.z])
	if action_mode == "adjacent26":
		for index in range(27):
			var destination := current_grid + _adjacent_offset(index)
			var available := index == 6 or not grid_manager.trace_direct_cells(current_grid, destination, penalize_nfz_entry_in_simulation).is_empty()
			obs.append(1.0 if available else 0.0)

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

	_clearance_cache_enabled = false
	_clearance_states.clear()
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
	var cost := _plan_cost
	_plan_cost = 0.0
	if is_instance_valid(grid_manager) and grid_manager.mission == "coverage":
		_coverage_elapsed_steps += 1
		cost += coverage_time_coefficient * _coverage_elapsed_steps
	return _mission_reward() - cost

static func coverage_speed_reward(max_bonus: float, elapsed: int, limit: int) -> float:
	var remaining := clampf(1.0 - float(elapsed) / maxi(1, limit), 0.0, 1.0)
	return max_bonus * remaining * remaining


func _mission_reward() -> float:
	if not is_instance_valid(grid_manager):
		return 0.0

	if grid_manager.is_patrol():
		return _get_patrol_reward()
	if grid_manager.is_route_mission():
		var route_reward := 0.0
		var mission = grid_manager.route_mission
		if mission:
			route_reward = mission.take_credit(drone.drone_id)
		if _invalid_move_penalized:
			_invalid_move_penalized = false
			route_reward -= patrol_invalid_move_penalty
		return route_reward - _get_failure_penalty()

	# Consume team discoveries on the tick of the scan. Macro PPO discounts
	# these ticks itself, including time spent in flight or on a rejected move.
	var current_voxels := grid_manager.visited_cells.size()
	var discoveries := maxi(0, current_voxels - previous_discovered_voxels)
	previous_discovered_voxels = current_voxels
	var credited: float = float(discoveries)
	if grid_manager.individual_discovery_fraction > 0.0:
		var fraction: float = grid_manager.individual_discovery_fraction
		var individual: float = grid_manager.take_discovery_credit(drone.drone_id)
		var count: int = get_tree().get_nodes_in_group("drones").size()
		credited = (1.0 - fraction) * discoveries + fraction * individual * count
	var scan_reward := credited * voxel_reward_weight
	if coverage_reward_total >= 0.0:
		scan_reward = coverage_reward_total * credited / maxi(1, grid_manager.total_traversable_cells)
	var rejected := _invalid_move_penalized
	_invalid_move_penalized = false
	if rejected:
		scan_reward -= invalid_move_penalty
	var failure_penalty := _get_failure_penalty()
	if failure_penalty > 0.0:
		return scan_reward - failure_penalty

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
		var limit := maxi(1, max_episode_steps)
		var scene := get_tree().current_scene
		if scene and scene.has_node("Sync"):
			var sync = scene.get_node("Sync")
			if sync.max_episode_timesteps > 0:
				limit = sync.max_episode_timesteps
		return scan_reward + completion_bonus + coverage_speed_reward(coverage_speed_bonus, _coverage_elapsed_steps, limit)

	# Apply movement shaping once, when this action finishes.
	if rejected or _navigator_has_target() or executing_mpc_batch or not is_instance_valid(drone):
		return scan_reward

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

	reward = scan_reward - revisit_total

	if _waypoint_aborted_due_to_hazard:
		_waypoint_aborted_due_to_hazard = false
		reward -= dangerous_action_penalty

	# 3. Frontier shaping.
	if _frontier_target.is_finite():
		var progress: float = clampf(
			_decision_origin.distance_to(_frontier_target) - pos.distance_to(_frontier_target),
			-1.0,
			1.0
		)

		reward += progress * frontier_shaping_weight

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
	# Episodes end for the swarm, while each drone pays for its own failure.
	if violated:
		return nfz_violation_penalty
	if hit_obstacle:
		return obstacle_collision_penalty
	if hit_teammate:
		return teammate_collision_penalty
	if battery_depleted:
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
		if grid_manager.is_route_mission():
			var mission = grid_manager.route_mission
			if mission and (mission.succeeded or mission.failed):
				if is_instance_valid(swarm_controller) and not swarm_controller.swarm_failed:
					swarm_controller.trigger_swarm_failure("Mission Success [SUCCESS]" if mission.succeeded else "Mission failure", actions_taken)
				_snapshot_terminal_stats()
				done = true
				needs_reset = true
				return true
		elif not grid_manager.is_patrol() and grid_manager.get_coverage_percentage() >= coverage_threshold:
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

	var success: bool = is_instance_valid(grid_manager) and not grid_manager.is_patrol() and not grid_manager.is_route_mission() and coverage >= coverage_threshold and (reason.is_empty() or reason == "Coverage Success [SUCCESS]")

	if is_instance_valid(grid_manager) and grid_manager.is_route_mission() and grid_manager.route_mission:
		success = grid_manager.route_mission.succeeded and reason == "Mission Success [SUCCESS]"
	var swarm_obs: bool = hit_obstacle or ("Obstacle" in reason)
	var swarm_team: bool = hit_teammate or ("Teammate" in reason)
	var swarm_battery: bool = battery_depleted or ("Battery" in reason)

	_terminal_snapshot = [
		float(coverage),
		1.0 if success else 0.0,
		1.0 if swarm_obs else 0.0,
		1.0 if violated else 0.0,
		1.0 if swarm_team else 0.0,
		1.0 if swarm_battery else 0.0
	]


func get_terminal_info() -> Dictionary:
	_snapshot_terminal_stats()
	var route_metrics: Dictionary = {}
	if grid_manager.is_route_mission() and grid_manager.route_mission:
		route_metrics = grid_manager.route_mission.metrics(swarm_controller.drones.size())
	return {
		"drone_id": drone.drone_id,
		"collision_event": swarm_controller.collision_event.duplicate(true) if is_instance_valid(swarm_controller) else {},
		"drone_distance": navigator.episode_distance if is_instance_valid(navigator) else 0.0,
		"contact_fraction": route_metrics.get("contact_fraction", 0.0),
		"distance_error": route_metrics.get("distance_error", 0.0),
		"longest_loss": route_metrics.get("longest_loss", 0.0),
		"reacquisition_seconds": route_metrics.get("reacquisition_seconds", 0.0),
		"formation_rms": route_metrics.get("formation_rms", 0.0),
		"formation_worst": route_metrics.get("formation_worst", 0.0),
		"formation_time": route_metrics.get("formation_time", 0.0),
		"minimum_separation": route_metrics.get("minimum_separation") if grid_manager.is_route_mission() else (
			swarm_controller.minimum_swept_separation if is_instance_valid(swarm_controller) and is_finite(swarm_controller.minimum_swept_separation) else null),
		"layout_hash": swarm_controller.layout_hash,
		"start_state_hash": swarm_controller.start_state_hash,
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
		"joint_denials": joint_denials,
		"joint_denial_streak": joint_denial_streak,
		"joint_max_denial_streak": joint_max_denial_streak,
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
	var schema := ("graph_trajectory_v1" if graph_observations else "rolling_trajectory_v1") if action_mode == "trajectory" else "navigation_v1"
	if action_mode == "adjacent26":
		schema = "adjacent26_v1"
	schema += "_clearance_v3"
	if grid_manager.is_route_mission():
		schema = grid_manager.mission + "_" + schema
	return {
		"observation_schema": schema,
		"adjacent_safety": adjacent_safety,
		"coordinated_frontiers": grid_manager.coordinated_frontiers,
		"individual_discovery_fraction": grid_manager.individual_discovery_fraction,
		"adjacent_geometry_version": "adjacent_joint_boxes_v2" if adjacent_safety == "enforce" else ("adjacent_joint_boxes_v1" if adjacent_safety == "shadow" else "legacy"),
		"mission_parameters": grid_manager.route_mission.settings() if grid_manager.route_mission else {},
		"mission_seed": grid_manager.mission_seed,
		"observation_distance_scale": max_distance_reference,
		"peer_capacity": max_tracked_teammates,
		"graph_observations": graph_observations,
		"peer_state_offset": 8 + max_tracked_frontiers * 3 + max_tracked_nfz * 3 + max_tracked_obstacles * 8,
		"peer_plan_offset": 8 + max_tracked_frontiers * 3 + max_tracked_nfz * 3 + max_tracked_obstacles * 8 + max_tracked_teammates * 8 + 21,
		"agent_count": scene.get_node("Swarm Controller").drones.size(),
		"layout_seed_schema": "isolated_nfz_v2",
		"spawn_valid": swarm_controller.spawn_valid,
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
		"max_tracked_frontiers": max_tracked_frontiers,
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
		"coverage_reward_total": coverage_reward_total,
		"completion_bonus": completion_bonus,
		"coverage_time_coefficient": coverage_time_coefficient,
		"coverage_speed_bonus": coverage_speed_bonus,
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
		"trajectory_replan_steps": 1 if action_mode == "trajectory" else mpc_execution_steps,
		"trajectory_plan_cost_weight": trajectory_plan_cost_weight,
		"trajectory_encoding": "adjacent_gru_v1" if action_mode == "trajectory" else "",
		"local_step_cells": LOCAL_STEP_CELLS if action_mode == "local_step" else 0,
		"discrete_step_cells": 1 if action_mode == "adjacent26" else (grid_manager.octree_step_size if action_mode == "discrete" else 0),
		"obstacles": obstacle_spawner.spawn_count,
		"no_fly_zones": nfz_manager.num_zones,
		"trajectory_waypoints": mpc_prediction_horizon,
		"trajectory_execution_waypoints": mpc_execution_steps,
	}


# ============================================================
# RESET
# ============================================================

func reset() -> void:
	_clearance_frame = -1
	_clearance_states.clear()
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
	_coverage_elapsed_steps = 0
	joint_wait = false
	joint_denials = 0
	joint_denial_streak = 0
	joint_max_denial_streak = 0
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

	_frontier_target = Vector3.INF
	_decision_origin = Vector3.ZERO

	_prev_nearest_obstacle_dist = -1.0
	_current_nearest_obstacle_dist = -1.0
	_current_nearest_closing_speed = 0.0

	_transit_min_obstacle_dist = INF
	_current_obstacle_distances.clear()

	recent_positions.clear()

	pending_waypoints.clear()
	pending_waypoint_index = 0
	executing_mpc_batch = false

	_clear_plan()
	_plan_cost = 0.0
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
