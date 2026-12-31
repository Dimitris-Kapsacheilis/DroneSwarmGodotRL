extends SceneTree

var failures: Array[String] = []
var scene: Node
var grid: GridManager
var swarm: Node
var drone: Node3D
var controller: Node
var nav: Node


func _initialize() -> void:
	_run.call_deferred()


func _check(condition: bool, message: String) -> void:
	if not condition:
		failures.append(message)
		push_error(message)


func _run() -> void:
	scene = preload("res://scenes/swarm_test.tscn").instantiate()
	grid = scene.get_node("GridManager")
	swarm = scene.get_node("Swarm Controller")
	scene.get_node("NoFlyZoneManager").num_zones = 0
	scene.get_node("Obstacles").spawn_count = 0
	scene.get_node("Obstacles").training_map = "standard"
	root.add_child(scene)
	current_scene = scene
	drone = swarm.drones[0]
	controller = drone.get_node("AIController3D")
	# Isolate mission credit and frontier shaping from navigation safety shaping.
	controller.obstacle_shaping_weight = 0.0
	controller.obstacle_proximity_weight = 0.0
	controller.obstacle_closing_penalty_weight = 0.0
	controller.transit_near_miss_weight = 0.0
	controller.teammate_proximity_weight = 0.0
	controller.teammate_closing_penalty_weight = 0.0
	controller.swarm_dispersion_bonus_weight = 0.0
	controller.trajectory_plan_cost_weight = 0.0
	controller.coverage_time_coefficient = 0.0
	controller.coverage_speed_bonus = 0.0
	nav = drone.get_node("Navigator")
	_check_coverage_credit()
	_check_frontier_progress()
	_check_plan_features()
	_check_adjacent26()
	_check_relaxed_clearance()
	_check_clearance()
	if failures.is_empty():
		print("Passed controller reward timing, frontier progress, trajectory observations and clearance checks.")
	quit(0 if failures.is_empty() else 1)


func _check_adjacent26() -> void:
	grid.reset_grid()
	_reset("coverage", "adjacent26")
	nav.flight_speed = 300.0
	var origin := Vector3i(5, 5, 5)
	var seen := {}
	for index in range(27):
		var offset: Vector3i = controller._adjacent_offset(index)
		seen[offset] = true
		_check(absi(offset.x) <= 1 and absi(offset.y) <= 1 and absi(offset.z) <= 1,
			"Adjacent action exceeds one voxel per axis")
		if index == 6:
			_check(offset == Vector3i.ZERO, "Hold must be index 6")
			continue
		controller.set_action({"flight_waypoint": index})
		_check(nav.has_target, "Adjacent action failed to start: %d" % index)
		nav._physics_process(1.0 / 60.0)
		controller._physics_process(1.0 / 60.0)
		_check(grid.world_to_grid(drone.global_position) == origin + offset,
			"Adjacent action reached wrong voxel: %d" % index)
		drone.reset_flight_state(Vector3(5.5, 5.5, 5.5))
		controller.get_obs()
	_check(seen.size() == 27, "Adjacent actions must cover all 27 unique offsets")
	controller.set_action({"flight_waypoint": 6})
	_check(not nav.has_target, "Hold started movement")
	grid.register_blocked_cell(origin + Vector3i.RIGHT)
	var obs: Array = controller.get_obs()["obs"]
	_check(obs[-27] == 0.0, "Blocked neighbor was marked available")
	controller.set_action({"flight_waypoint": 0})
	_check(not nav.has_target, "Blocked neighbor was entered")
	grid.unregister_blocked_cell(origin + Vector3i.RIGHT)


func _reset(mission: String, mode: String) -> void:
	grid.mission = mission
	for peer in swarm.drones:
		var agent: Node = peer.get_node("AIController3D")
		agent.reset()
		agent.configure_actions(mode, 4, 2, 1)
	drone.reset_flight_state(Vector3(5.5, 5.5, 5.5))
	swarm.drones[1].reset_flight_state(Vector3(24.5, 24.5, 24.5))
	swarm.drones[2].reset_flight_state(Vector3(20.5, 24.5, 24.5))
	nav.flight_speed = 100.0
	controller.get_obs()


func _tick() -> void:
	nav._physics_process(1.0 / 60.0)
	controller._physics_process(1.0 / 60.0)
	controller.get_obs()


func _check_coverage_credit() -> void:
	_reset("coverage", "discrete")
	controller.frontier_shaping_weight = 0.0
	grid.register_blocked_cell(Vector3i(6, 5, 5))
	controller.set_action({"flight_waypoint": 0})
	grid._mark_visited(Vector3i.ONE)
	controller.get_obs()
	_check(is_equal_approx(controller.get_reward(), controller.voxel_reward_weight - controller.invalid_move_penalty),
		"A rejected action lost the current team's discovery or its own rejection penalty")
	_check(controller.actions_taken == 0, "A rejected proposal consumed the accepted-path budget")
	grid.unregister_blocked_cell(Vector3i(6, 5, 5))
	controller.set_action({"flight_waypoint": 0})
	for i in range(3):
		grid._mark_visited(Vector3i(2 + i, 1, 1))
		_tick()
		var expected: float = controller.voxel_reward_weight
		_check(is_equal_approx(controller.get_reward(), expected), "Incorrect voxel credit on movement tick %d" % i)
	_check(controller.actions_taken == 1, "A three-tick flight did not count as one accepted path")
	controller.coverage_threshold = 0.001
	grid._mark_visited(Vector3i(6, 1, 1))
	_check(is_equal_approx(controller.get_reward(), controller.voxel_reward_weight + controller.completion_bonus),
		"Completion discarded the final discovery")
	controller.coverage_threshold = 95.0


func _check_frontier_progress() -> void:
	_reset("coverage", "trajectory")
	controller.frontier_shaping_weight = 0.5
	grid._mark_visited(Vector3i(5, 5, 5))
	controller.get_obs()
	controller.get_reward()
	var target: Vector3 = controller.cached_centroids[0]
	var cell := grid.world_to_grid(target)
	var token: int = controller.DIRECTIONS.find(cell - grid.world_to_grid(drone.global_position))
	controller.set_action({"step_00": token, "step_01": token, "step_02": token, "step_03": token})
	grid._mark_visited(cell)
	_tick()
	var expected: float = controller.voxel_reward_weight + controller.frontier_shaping_weight
	_check(is_equal_approx(controller.get_reward(), expected), "Reaching a frontier was scored against its replacement")


func _check_plan_features() -> void:
	_reset("patrol", "trajectory")
	nav.flight_speed = 36.0 # Cross a cell face before reaching the next center.
	controller.set_action({"step_00": 0, "step_01": 2, "step_02": 4, "step_03": 4})
	_tick()
	var obs: Array = controller.get_obs()["obs"]
	_check(not controller.is_ready_for_decision() and obs.slice(-16, -12) == [1.0, 0.0, 0.0, 1.0],
		"In-flight commitment lost its signed direction after crossing the cell face")
	_tick()
	obs = controller.get_obs()["obs"]
	_check(controller.is_ready_for_decision() and obs.slice(-16, -12) == [0.0, 1.0, 0.0, 1.0],
		"Arrival did not shift the encoded commitment")
	var observer: Node = swarm.drones[1].get_node("AIController3D")
	observer.max_distance_reference = 5.0
	obs = observer.get_obs()["obs"]
	_check(obs.all(func(x: float) -> bool: return is_finite(x) and absf(x) <= 1.0),
		"Distant published plans exceeded the declared observation bounds")


func _check_relaxed_clearance() -> void:
	_reset("coverage", "adjacent26")
	var peer: Node3D = swarm.drones[1]
	peer.reset_flight_state(drone.global_position + Vector3.RIGHT * 0.6)
	var away: Vector2 = controller._evaluate_dynamic_clearance(drone.global_position, drone.global_position + Vector3.LEFT, 0, [], [peer])
	var toward: Vector2 = controller._evaluate_dynamic_clearance(drone.global_position, drone.global_position + Vector3.RIGHT, 0, [], [peer])
	_check(away.y >= 0.0 and toward.y < 0.0, "A close drone must be able to move away while movement toward a teammate is rejected")
	_check(is_equal_approx(controller.critical_teammate_radius, 1.0), "Teammate abort radius must be one unit")


func _check_clearance() -> void:
	_reset("patrol", "trajectory")
	# Exercise the long-horizon prediction independently of the default tuning.
	controller.mpc_base_clearance = 2.5
	controller.mpc_max_clearance = 5.0
	var obstacle := StaticBody3D.new()
	scene.add_child(obstacle)
	obstacle.add_to_group("obstacles")
	obstacle.global_position = drone.global_position + Vector3.BACK * 3.2
	var clear: Array = controller.get_obs()["obs"]
	var peer_nav: Node = swarm.drones[1].get_node("Navigator")
	peer_nav.velocity = Vector3.LEFT * 60.0
	var with_distant_peer: Array = controller.get_obs()["obs"]
	var clearance_offset: int = 11 + 3 * controller.max_tracked_frontiers + 3 * controller.max_tracked_nfz + 8 * controller.max_tracked_obstacles + 8 * controller.max_tracked_teammates + 7
	_check(clear[clearance_offset] > 0.0 and is_equal_approx(clear[clearance_offset], with_distant_peer[clearance_offset]),
		"A distant approaching teammate changed the clearance required for a stationary obstacle")
	controller.set_action({"step_00": 0, "step_01": 0, "step_02": 0, "step_03": 0})
	_check(nav.has_target, "The planner rejected a clear route because of an unrelated distant teammate")
	nav.cancel_current_target()
	swarm.drones[1].reset_flight_state(drone.global_position + Vector3.RIGHT * 3.5)
	peer_nav.velocity = Vector3.LEFT * 60.0
	var approaching: Array = controller.get_obs()["obs"]
	_check(approaching[clearance_offset] < 0.0, "A nearby closing teammate lost its clearance margin")
	controller.set_action({"step_00": 0, "step_01": 0, "step_02": 0, "step_03": 0})
	_check(not nav.has_target, "The planner accepted a route through an approaching teammate")
	obstacle.global_position = drone.global_position + Vector3.BACK * 1.5
	var positions: Array[Vector3] = []
	swarm._try_spawn_cell(grid.world_to_grid(drone.global_position), positions)
	_check(positions.is_empty(), "A drone could spawn too close to an obstacle to make any legal move")
	obstacle.free()

	# Movement takes one physics tick, but the second edge starts at tick four.
	controller.configure_actions("trajectory", 4, 2, 4)
	var tick := Engine.time_scale / Engine.physics_ticks_per_second
	nav.flight_speed = 2.0 / tick
	swarm.drones[1].reset_flight_state(drone.global_position + Vector3.RIGHT * 9.0)
	peer_nav.velocity = Vector3.LEFT / tick
	controller.set_action({"step_00": 0, "step_01": 0, "step_02": 0, "step_03": 0})
	_check(not nav.has_target and controller.last_validated_horizon == 1,
		"Clearance at the second commitment ignored the wait between decisions")
