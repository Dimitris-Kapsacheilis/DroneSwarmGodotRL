
extends AIController3D

const drone_observations = preload("res://scripts/drone_observations.gd")
const drone_safety = preload("res://scripts/drone_safety.gd")
const drone_rewards = preload("res://scripts/drone_rewards.gd")
const drone_episode_metrics = preload("res://scripts/drone_episode_metrics.gd")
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
var observation_ages := false
const OBSERVATION_AGE_SCALE_TICKS := 120.0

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
## Conservative sphere enclosing the default drone collision box, including its offset.
@export var safety_drone_radius: float = 0.89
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
## Relative obstacle speed scale for normal flight in world units per second.
@export var obstacle_velocity_reference: float = 20.0
@export var max_distance_reference: float = 30.0
@export var prediction_horizon_seconds: float = 2.5


func get_expected_observation_size() -> int:
	var age_size := 1 + max_tracked_teammates if observation_ages else 0
	var original_size: int = (
		11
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
		return original_size + (max_tracked_teammates + 1) * mpc_prediction_horizon * 4 + 7 + 12 + 6 + (max_tracked_teammates if graph_observations else 0) + age_size

	var teammate_prediction_size: int = (
		max_tracked_teammates
		* mpc_prediction_horizon
		* 3
	)

	var route_features := 3 * _categorical_action_count() if action_mode == "bounded_routes" else 0
	if action_mode == "adjacent26":
		route_features = 27
	return original_size + teammate_prediction_size + 7 + route_features + age_size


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
## Optional simulator-truth obstacle cost per reward tick. Zero preserves legacy rewards.
@export_range(0.0, 10.0, 0.01) var obstacle_risk_weight: float = 0.0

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
var hit_wildlife := false
var wildlife_near_ticks := 0
var wildlife_min_clearance := INF
var moving_obstacle_near_samples := 0
var moving_obstacle_min_clearance := INF
var hit_moving_obstacle := false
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
	deliver_timed_acknowledgments()
	if done or violated or hit_obstacle or hit_teammate or battery_depleted:
		return

	if not _signals_connected or not is_instance_valid(drone):
		_resolve_drone_and_navigator()
		_connect_drone_signals()

	if not is_instance_valid(drone):
		return

	var drone_pos: Vector3 = drone.global_position
	# Sample at 10 Hz on a 60 Hz simulation. Distances are measured to
	# wildlife boxes, and only recorded within the 8-unit sensing radius.
	if Engine.get_physics_frames() % 6 == 0:
		var closest_wildlife := INF
		var closest_moving := INF
		for body in get_tree().get_nodes_in_group("obstacles"):
			if body.has_method("distance_to_surface") and drone_pos.distance_squared_to(body.global_position) < 64.0:
				closest_wildlife = minf(closest_wildlife, body.distance_to_surface(drone_pos))
			if body.is_in_group("moving_obstacles") and drone_pos.distance_squared_to(body.global_position) < 64.0:
				var distance: float = drone_pos.distance_to(body.global_position)
				if body.has_method("distance_to_surface"):
					distance = body.distance_to_surface(drone_pos)
				else:
					var tag := body.get_node_or_null("ObstacleTag")
					if tag is ObstacleTag:
						distance = maxf(0.0, distance - tag.bounding_radius)
				closest_moving = minf(closest_moving, distance)
		if is_finite(closest_wildlife):
			wildlife_min_clearance = minf(wildlife_min_clearance, closest_wildlife)
			if closest_wildlife < 2.0:
				wildlife_near_ticks += 1
		if is_finite(closest_moving):
			moving_obstacle_min_clearance = minf(moving_obstacle_min_clearance, closest_moving)
			if closest_moving < 2.0:
				moving_obstacle_near_samples += 1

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

	# Optional simulation contingency. It ends the trial before depletion.
	if drone.battery_reserve_abort > 0.0:
		var estimated_charge: float = _get_battery_ratio()
		if drone.domain_model != null:
			estimated_charge = drone.battery_diagnostics().estimated_lower_bound
		if estimated_charge <= drone.battery_reserve_abort:
			if drone.battery_reserve_mode in ["return", "land"] and is_instance_valid(swarm_controller):
				if not swarm_controller.is_recovering():
					swarm_controller.begin_recovery(drone.drone_id, drone.battery_reserve_mode == "land")
					cancel_pending_timed_command()
					return
			else:
				if is_instance_valid(navigator):
					navigator.cancel_current_target()
				if is_instance_valid(swarm_controller) and not swarm_controller.swarm_failed:
					swarm_controller.trigger_swarm_failure("Reserve Abort (" + drone.name + ")", actions_taken)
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
		# Estimated modes revalidate through delivered occupancy in the coordinator.
		and adjacent_safety != "estimated"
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
		hit_wildlife = collider.has_method("distance_to_surface")
		hit_moving_obstacle = collider.is_in_group("moving_obstacles")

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

	# Forecast the next portion of the commanded edge in the moving body's
	# frame. The old center-line test missed obstacles entering the edge.
	if not should_abort:
		var seconds := minf(1.0, flight_vector.length() / maxf(navigator.effective_speed(), 0.001))
		var end := drone_pos + flight_vector.limit_length(navigator.effective_speed() * seconds)
		var margin := _evaluate_dynamic_clearance(drone_pos, end, 0, _get_obstacles(), [],
			maxf(seconds, Engine.time_scale / Engine.physics_ticks_per_second), critical_obstacle_radius)
		should_abort = margin.y < 0.0

	# Teammate safety.
	if not should_abort and enable_teammate_collision and adjacent_safety not in ["enforce", "estimated"]:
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
	cancel_pending_timed_command()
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
	if is_instance_valid(swarm_controller) and swarm_controller.is_recovering():
		return false
	return not done and not needs_reset and _awaiting_ack_id < 0 and pending_timed_command.is_empty() and not executing_mpc_batch and not _navigator_has_target()

func cancel_pending_timed_command() -> void:
	ack_timed_command("cancelled")
	pending_timed_command.clear()

var pending_timed_command: Dictionary = {}
var timed_command_drops := 0
var timed_command_expirations := 0
var timed_command_deliveries := 0
var timed_command_ack_counts := {"queued": 0, "received": 0, "accepted": 0, "started": 0, "completed": 0, "denied": 0, "expired": 0, "dropped": 0, "cancelled": 0}
var timed_command_last_ack: Dictionary = {}
var timed_command_timeline: Dictionary = {}

func record_realized_motion() -> void:
	if _active_timed_id >= 0 and timed_command_timeline.has("started") and not timed_command_timeline.has("realized_motion"):
		timed_command_timeline["realized_motion"] = drone.domain_model.tick

var timed_command_received_ack: Dictionary = {}
var timed_ack_packets: Array = []
var timed_ack_lost := 0
var timed_ack_delivered := 0
var _timed_ack_sequence := 0
var _received_ack_sequence := -1
var _timed_sequence := 0
var _active_timed_id := -1
const ACK_GRACE_TICKS := 8
var _awaiting_ack_id := -1
var _ack_deadline := -1
var timed_ack_timeouts := 0

func ack_timed_command(status: String) -> void:
	if _active_timed_id < 0 or not timed_command_ack_counts.has(status):
		return
	timed_command_ack_counts[status] += 1
	var model = drone.domain_model if is_instance_valid(drone) else null
	timed_command_last_ack = {"id": _active_timed_id, "status": status,
		"session": model.episode_seed if model != null else 0, "tick": model.tick if model != null else 0}
	if status in ["accepted", "started", "completed", "denied", "expired", "cancelled"]:
		timed_command_timeline[status] = model.tick if model != null else 0
	# Local lifecycle records are distinct from acknowledgments returned over
	# the simulated link. A dropped command has no remote acknowledgment.
	if model != null and model.has_source("communications") and status not in ["queued", "dropped"]:
		_timed_ack_sequence += 1
		var packet := timed_command_last_ack.duplicate(true)
		packet["sequence"] = _timed_ack_sequence
		packet["due"] = model.tick + 1 + mini(3, int(model.draw("ack_delay", drone.drone_id, _timed_ack_sequence) * 4.0))
		if model.draw("ack_loss", drone.drone_id, _timed_ack_sequence) < float(model.vehicles[drone.drone_id].link_loss):
			timed_ack_lost += 1
		else:
			timed_ack_packets.append(packet)
	if status in ["completed", "denied", "expired", "dropped", "cancelled"]:
		if _awaiting_ack_id == _active_timed_id and model != null:
			_ack_deadline = model.tick + ACK_GRACE_TICKS
		_active_timed_id = -1

func deliver_timed_acknowledgments() -> void:
	var model = drone.domain_model if is_instance_valid(drone) else null
	if model == null:
		return
	var pending: Array = []
	for packet: Dictionary in timed_ack_packets:
		if int(packet.session) != model.episode_seed:
			continue
		if int(packet.due) > model.tick:
			pending.append(packet)
			continue
		timed_ack_delivered += 1
		if int(packet.sequence) > _received_ack_sequence:
			_received_ack_sequence = int(packet.sequence)
			timed_command_received_ack = packet.duplicate(true)
			if int(packet.get("id", -1)) == _awaiting_ack_id and packet.status in ["completed", "denied", "expired", "cancelled"]:
				_awaiting_ack_id = -1
				_ack_deadline = -1
	timed_ack_packets = pending
	if _awaiting_ack_id >= 0 and _ack_deadline >= 0 and model.tick > _ack_deadline:
		timed_ack_timeouts += 1
		_awaiting_ack_id = -1
		_ack_deadline = -1

# The coordinator calls this only for a newly received policy decision.
func queue_timed_command(action) -> bool:
	var model = drone.domain_model
	if action_mode != "adjacent26" or model == null or not model.has_source("communications") or adjacent_safety not in ["enforce", "estimated"]:
		return false
	if _awaiting_ack_id >= 0:
		return true
	if not pending_timed_command.is_empty():
		return true
	var id: int = drone.drone_id
	var delay := 1 + mini(3, int(model.draw("command_delay", id, model.tick) * 4.0))
	# Inference occupies simulated time even when Python itself is paused.
	var inference_ticks := 1 + mini(3, int(model.draw("inference_duration", id, model.tick) * 4.0))
	timed_command_timeline = {"capture": model.tick, "inference_start": model.tick,
		"inference_finish": model.tick + inference_ticks, "issue": model.tick + inference_ticks}
	var dropped: bool = model.draw("command_loss", id, model.tick) < float(model.vehicles[id].link_loss)
	var saved = action.duplicate(true) if action is Array or action is Dictionary else action
	_timed_sequence += 1
	_active_timed_id = _timed_sequence
	_awaiting_ack_id = _active_timed_id
	# A dropped command has no return acknowledgment. Bound that wait as
	# soon as the request is queued.
	_ack_deadline = model.tick + inference_ticks + delay + 2 + ACK_GRACE_TICKS if dropped else -1
	ack_timed_command("queued")
	pending_timed_command = {"session": model.episode_seed, "action": saved, "due": model.tick + inference_ticks + delay,
		"capture": model.tick, "inference_start": model.tick,
		"inference_finish": model.tick + inference_ticks, "issue": model.tick + inference_ticks,
		"deadline": model.tick + inference_ticks + delay + 2, "dropped": dropped}
	return true

# Call before arbitration. A returned action is always revalidated at its
# execution position. Empty means the command is still in transit or absent.
func take_timed_command() -> Dictionary:
	if pending_timed_command.is_empty():
		return {}
	var model = drone.domain_model
	if model == null or not model.has_source("communications"):
		cancel_pending_timed_command()
		return {}
	if model.episode_seed != int(pending_timed_command.session) or model.tick < int(pending_timed_command.capture):
		cancel_pending_timed_command()
		return {}
	if model.tick < int(pending_timed_command.due):
		return {}
	var result := pending_timed_command.duplicate(true)
	if not result.dropped:
		timed_command_timeline["receipt"] = model.tick
	pending_timed_command.clear()
	result["expired"] = model.tick > int(result.deadline)
	if result.dropped:
		timed_command_drops += 1
		ack_timed_command("dropped")
	elif result.expired:
		timed_command_expirations += 1
		ack_timed_command("expired")
	else:
		timed_command_deliveries += 1
		ack_timed_command("received")
	return result


var adjacent_safety := "legacy"
var joint_wait := false
var joint_denials := 0
var joint_denial_streak := 0
var joint_max_denial_streak := 0

# Read-only proposal. The normal controller remains responsible for committing it.
func adjacent_proposal(action) -> Dictionary:
	var values := _extract_action_values(action)
	var start: Vector3 = drone.global_position
	if adjacent_safety == "estimated" and drone.domain_model != null:
		start = drone.domain_model.estimated_position(drone.drone_id, start)
	if values.size() != 1 or values[0] != floor(values[0]) or values[0] < 0 or values[0] > 26:
		return {"valid": false, "start": start, "values": values, "reason": "malformed"}
	var index := int(values[0])
	var cell: Vector3i = grid_manager.world_to_grid(start)
	var target := cell + _adjacent_offset(index)
	if target == cell:
		if adjacent_safety == "estimated":
			# Only delivered occupancy is available. It contains no velocity.
			var known_safe := grid_manager.policy_cell_free(cell, penalize_nfz_entry_in_simulation, drone.drone_id)
			return {"valid": known_safe, "hold": true, "start": start, "values": values,
				"reason": "hold" if known_safe else "hold_unknown_or_occupied"}
		var hold_seconds := maxi(_decision_ticks, 1) * Engine.time_scale / Engine.physics_ticks_per_second
		var hold_margin := _evaluate_dynamic_clearance(start, start, 0, _get_obstacles(), [],
			hold_seconds)
		return {"valid": hold_margin.y >= 0.0, "hold": true, "start": start, "values": values,
			"reason": "hold" if hold_margin.y >= 0.0 else "incoming_obstacle"}
	if (adjacent_safety == "estimated" and not grid_manager.policy_trace_safe(cell, target, penalize_nfz_entry_in_simulation, drone.drone_id)) or (adjacent_safety != "estimated" and grid_manager.trace_direct_cells(cell, target, penalize_nfz_entry_in_simulation).is_empty()):
		return {"valid": false, "start": start, "values": values, "reason": "static"}
	var end: Vector3 = grid_manager.grid_to_world(target)
	if adjacent_safety == "estimated":
		# Static obstacles are represented by the delivered voxel map. The joint
		# coordinator checks peer geometry separately using received estimates.
		return {"valid": true, "hold": false, "start": start, "end": end,
			"legacy_valid": true, "values": values, "reason": "move"}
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

	if joint_wait and adjacent_safety in ["enforce", "estimated"]:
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
		if adjacent_safety == "estimated" and drone.domain_model != null:
			cell = grid_manager.world_to_grid(drone.domain_model.estimated_position(drone.drone_id, drone.global_position))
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
	ack_timed_command("denied")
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
	if adjacent_safety == "estimated" and drone.domain_model != null:
		previous_world = drone.domain_model.estimated_position(drone.drone_id, previous_world)
		previous_coord = grid_manager.world_to_grid(previous_world)

	var validated_points: Array[Vector3i] = []
	var requested_movement := false
	var rejection := ""
	var obstacles := _get_obstacles()
	var teammates := [] if adjacent_safety in ["enforce", "estimated"] and action_mode == "adjacent26" else _get_teammates()

	var rolling := action_mode == "trajectory"
	var check_count := mpc_execution_steps if rolling else predicted_points.size()
	for i in range(check_count):
		var candidate: Vector3i = predicted_points[i]

		if candidate == previous_coord:
			continue
		requested_movement = true

		var static_safe := grid_manager.policy_trace_safe(previous_coord, candidate, penalize_nfz_entry_in_simulation, drone.drone_id) if adjacent_safety == "estimated" else not grid_manager.trace_direct_cells(previous_coord, candidate, penalize_nfz_entry_in_simulation).is_empty()
		if not static_safe:
			rejection = "static"
			if rolling or adaptive_horizon_enabled:
				break

			_reject_move(rejection)
			return

		var candidate_world: Vector3 = grid_manager.grid_to_world(
			candidate
		)

		var clearance := Vector2(INF, 1.0) if adjacent_safety == "estimated" else _evaluate_dynamic_clearance(previous_world, candidate_world, i, obstacles, teammates)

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
		ack_timed_command("started")
		ack_timed_command("completed")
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
		ack_timed_command("completed")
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
		ack_timed_command("denied")
		_clear_plan()
		_reject_move("static")
		pending_waypoints.clear()
		pending_waypoint_index = 0
		executing_mpc_batch = false
		return

	if pending_waypoint_index == 0:
		ack_timed_command("started")
		actions_taken += 1
		_started_moves += 1
	pending_waypoint_index += 1


# ============================================================
# ADAPTIVE MPC CLEARANCE
# ============================================================

func required_clearance(step_index: int) -> float:
	return drone_safety.required_clearance(self, step_index)

var _clearance_frame := -1
var _clearance_states: Dictionary = {}
var _clearance_cache_enabled := false

func _evaluate_dynamic_clearance(
	drone_start: Vector3,
	drone_end: Vector3,
	trajectory_index: int,
	obstacles: Array,
	teammates: Array,
	duration_override: float = -1.0,
	clearance_override: float = -1.0
) -> Vector2:
	return drone_safety._evaluate_dynamic_clearance(self, drone_start, drone_end, trajectory_index, obstacles, teammates, duration_override, clearance_override)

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

func _policy_cell_free(cell: Vector3i) -> bool:
	return grid_manager.policy_cell_free(cell, false, drone.drone_id) if adjacent_safety == "estimated" else grid_manager.is_cell_strictly_free(cell)

func _policy_adjacent_safe(from_cell: Vector3i, to_cell: Vector3i) -> bool:
	if adjacent_safety == "estimated":
		return grid_manager.policy_trace_safe(from_cell, to_cell, penalize_nfz_entry_in_simulation, drone.drone_id)
	return not grid_manager.trace_direct_cells(from_cell, to_cell, penalize_nfz_entry_in_simulation).is_empty()

# The delivered map contains voxel returns, without true object identities or
# velocities. Moving-obstacle tracking requires a separate estimator.
func _estimated_obstacles() -> Array:
	var detected := []
	var model = drone.domain_model
	if model != null:
		var occupied: Dictionary = model.local_occupied.get(drone.drone_id, {}) if model.onboard_arbitration else model.estimated_occupied
		for cell: Vector3i in occupied:
			detected.append({"pos": grid_manager.grid_to_world(cell), "vel": Vector3.ZERO})
	return detected

func _estimated_directional_clearance(start: Vector3, end: Vector3, obstacles: Array, peers: Dictionary) -> float:
	var required := maxf(safety_drone_radius, maxf(required_clearance(0), 0.001))
	var margin := 1.0
	var states: Array = []
	states.append_array(obstacles)
	states.append_array(peers.values())
	for state: Dictionary in states:
		# Compare the entire relative-motion segment, including a stationary
		# command. Only delivered positions and velocities enter this check.
		var duration := mpc_prediction_seconds / maxi(1, mpc_prediction_horizon)
		var relative_start := start - Vector3(state.pos)
		var relative_end := end - (Vector3(state.pos) + Vector3(state.vel) * duration)
		var closest := Geometry3D.get_closest_point_to_segment(Vector3.ZERO, relative_start, relative_end)
		margin = minf(margin, (closest.length() - required) / required)
	return margin

func get_obs() -> Dictionary:
	return drone_observations.get_obs(self)

# ============================================================
# DYNAMIC PREDICTION HELPERS
# ============================================================

func _extract_velocity(node: Node3D) -> Vector3:
	if not is_instance_valid(node):
		return Vector3.ZERO

	# A body's published velocity is current when the body updates before its tag.
	if _has_property(node, "velocity"):
		return _get_node_velocity(node)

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
	return drone_rewards.get_reward(self)

## Truth-based risk signal for any obstacle, including while holding.
func _obstacle_risk_cost() -> float:
	return drone_rewards._obstacle_risk_cost(self)

static func coverage_speed_reward(max_bonus: float, elapsed: int, limit: int) -> float:
	return drone_rewards.coverage_speed_reward(max_bonus, elapsed, limit)

func _mission_reward() -> float:
	return drone_rewards._mission_reward(self)

func _get_patrol_reward() -> float:
	return drone_rewards._get_patrol_reward(self)

func _get_failure_penalty() -> float:
	return drone_rewards._get_failure_penalty(self)

# ============================================================
# TERMINATION
# ============================================================

func get_done() -> bool:
	if needs_reset:
		return true

	if actions_taken >= max_episode_steps and not executing_mpc_batch and not _navigator_has_target() and not (is_instance_valid(swarm_controller) and swarm_controller.is_recovering()):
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

	if is_instance_valid(swarm_controller) and swarm_controller.is_recovering():
		return false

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
	return drone_episode_metrics._snapshot_terminal_stats(self)

func _domain_evaluation_diagnostics() -> Dictionary:
	return drone_episode_metrics._domain_evaluation_diagnostics(self)

func get_terminal_info() -> Dictionary:
	return drone_episode_metrics.get_terminal_info(self)

func get_run_settings() -> Dictionary:
	var scene := get_tree().current_scene
	var sync := scene.get_node("Sync")
	var schema := ("graph_trajectory_v1" if graph_observations else "rolling_trajectory_v1") if action_mode == "trajectory" else "navigation_v1"
	if action_mode == "adjacent26":
		schema = "adjacent26_v1"
	schema += "_clearance_v6_wind_v1"
	var wildlife_enabled: bool = get_tree().current_scene.has_node("Obstacles") and get_tree().current_scene.get_node("Obstacles").moving_wildlife
	if wildlife_enabled:
		schema += "_moving_obstacles_v5"
	if observation_ages:
		schema += "_ages_v2" if action_mode == "adjacent26" else "_ages_v1"
	if grid_manager.is_route_mission():
		schema = grid_manager.mission + "_" + schema
	return {
		"moving_obstacles": wildlife_enabled,
		"moving_encounters": str(obstacle_spawner.get("moving_encounters")) if is_instance_valid(obstacle_spawner) and _has_property(obstacle_spawner, "moving_encounters") else "off",
		"obstacle_risk_weight": obstacle_risk_weight,
		"domain_randomization": drone.domain_model != null and drone.domain_model.enabled,
		"domain_randomization_version": "exploratory_v8" if drone.domain_model != null and drone.domain_model.enabled else "exploratory_v1",
		"domain_map_family": drone.domain_model.map_family_override if drone.domain_model != null else "auto",
		"domain_profile_file": drone.domain_model.empirical_profile_path if drone.domain_model != null else "",
		"domain_profile_sha256": drone.domain_model.empirical_profile_hash if drone.domain_model != null else "",
		"domain_severity": drone.domain_model.severity if drone.domain_model != null else 1.0,
		"domain_clean_fraction": drone.domain_model.clean_fraction if drone.domain_model != null else 0.2,
		"domain_sources": ",".join(drone.domain_model.sources) if drone.domain_model != null else "localization,sensing,communications,motion,wind,map,battery",
		"observation_schema": schema,
		"adjacent_safety": adjacent_safety,
		"coordinated_frontiers": grid_manager.coordinated_frontiers,
		"individual_discovery_fraction": grid_manager.individual_discovery_fraction,
		"onboard_arbitration": drone.domain_model != null and drone.domain_model.onboard_arbitration,
		"adjacent_geometry_version": "adjacent_onboard_boxes_v1" if drone.domain_model != null and drone.domain_model.onboard_arbitration else ("adjacent_estimated_boxes_v1" if adjacent_safety == "estimated" else ("adjacent_joint_boxes_v2" if adjacent_safety == "enforce" else ("adjacent_joint_boxes_v1" if adjacent_safety == "shadow" else "legacy"))),
		"mission_parameters": grid_manager.route_mission.settings() if grid_manager.route_mission else {},
		"mission_seed": grid_manager.mission_seed,
		"observation_distance_scale": max_distance_reference,
		"obstacle_velocity_scale": obstacle_velocity_reference,
		"peer_capacity": max_tracked_teammates,
		"graph_observations": graph_observations,
		"observation_ages": observation_ages,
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
		"battery_reserve_abort_threshold": drone.battery_reserve_abort,
		"battery_reserve_mode": drone.battery_reserve_mode,
		"flight_speed": navigator.flight_speed,
		"wind_mps": drone.domain_model.physical_wind_mps if drone.domain_model != null else -1.0,
		"world_units_per_meter": navigator.world_units_per_meter,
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
	hit_wildlife = false
	hit_moving_obstacle = false
	moving_obstacle_near_samples = 0
	moving_obstacle_min_clearance = INF
	wildlife_near_ticks = 0
	wildlife_min_clearance = INF
	hit_teammate = false
	battery_depleted = false

	_invalid_move_penalized = false
	_waypoint_aborted_due_to_hazard = false

	actions_taken = 0
	_coverage_elapsed_steps = 0
	joint_wait = false
	cancel_pending_timed_command()
	_active_timed_id = -1
	_awaiting_ack_id = -1
	_ack_deadline = -1
	timed_ack_timeouts = 0
	_timed_sequence = 0
	timed_command_last_ack.clear()
	timed_command_timeline.clear()
	timed_command_received_ack.clear()
	timed_ack_packets.clear()
	timed_ack_lost = 0
	timed_ack_delivered = 0
	_timed_ack_sequence = 0
	_received_ack_sequence = -1
	for status in timed_command_ack_counts:
		timed_command_ack_counts[status] = 0
	timed_command_drops = 0
	timed_command_expirations = 0
	timed_command_deliveries = 0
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
	if (drone != null and drone.domain_model != null and drone.domain_model.has_source("localization")) or not obs_noise or std <= 0.0:
		return clampf(value, min_value, max_value)

	return clampf(
		value + _gaussian_noise(std),
		min_value,
		max_value
	)
