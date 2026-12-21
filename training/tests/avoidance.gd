extends SceneTree


func _initialize() -> void:
	_check_avoidance.call_deferred()


func _check_avoidance() -> void:
	var scene := preload("res://scenes/swarm_test.tscn").instantiate()
	var grid := scene.get_node("GridManager") as GridManager
	var zones := scene.get_node("NoFlyZoneManager")
	var swarm := scene.get_node("Swarm Controller")
	zones.num_zones = 0
	scene.get_node("Obstacles").spawn_count = 0
	root.add_child(scene)
	current_scene = scene

	var drone: Node3D = swarm.drones[0]
	var teammate: Node3D = swarm.drones[1]
	var controller := drone.get_node("AIController3D")
	controller.configure_actions("discrete", 1, 1, 4)
	drone.reset_flight_state(Vector3(5.5, 5.5, 5.5))
	teammate.reset_flight_state(Vector3(5.5, 5.5, 9.0))
	swarm.drones[2].reset_flight_state(Vector3(20.5, 20.5, 20.5))
	zones.instantiate_zone(Rect2(7.0, 4.0, 3.0, 3.0))
	grid.reset_grid()

	var obstacle := StaticBody3D.new()
	scene.add_child(obstacle)
	obstacle.add_to_group("obstacles")
	obstacle.global_position = Vector3(5.5, 9.5, 5.5)
	grid.obstacle_cells[Vector3i(5, 8, 5)] = true

	var obs: Array[float] = controller.get_obs()["obs"]
	var observations_ok := (
		is_equal_approx(obs[17], 1.5 / 30.0) and obs[18] == 0.0 and obs[19] == 0.0
		and is_equal_approx(obs[27], 4.0 / 30.0) and is_equal_approx(obs[52], 3.5 / 30.0)
		and obs[74] < 0.0 and obs[76] < 0.0 and obs[85] < 0.0 and obs[86] > 0.0
	)
	controller.set_action({"flight_waypoint": 0}) # NFZ along +X.
	controller.set_action({"flight_waypoint": 2}) # Obstacle along +Y.
	controller.set_action({"flight_waypoint": 4}) # Teammate along +Z.
	var rejections_ok: bool = controller._static_rejections == 2 and controller._dynamic_rejections == 1
	obstacle.remove_from_group("obstacles")
	if not observations_ok or not rejections_ok:
		push_error("Expected visible hazards and two static plus one dynamic rejection: %s %s" % [observations_ok, rejections_ok])
		quit(1)
		return

	controller.configure_actions("bounded_routes", 20, 3, 8)
	for origin in [Vector3i.ZERO, Vector3i.ONE, grid.grid_size - Vector3i.ONE]:
		for choice in range(19):
			var route: Array[Vector3i] = controller._bounded_route(origin, choice, 20)
			if route.size() != 20 or route.any(func(cell: Vector3i) -> bool: return not grid.is_within_bounds(cell)):
				push_error("A bounded route escaped the world box.")
				quit(1)
				return
	controller.set_action({"flight_waypoint": 0}) # In bounds, but the first move enters the NFZ.
	if controller._static_rejections != 3:
		push_error("Bounded route selection must still pass through the NFZ safety check.")
		quit(1)
		return

	grid.mission = "patrol"
	controller.get_reward() # Consume the blocked-action penalty before trying the same route.
	controller.penalize_nfz_entry_in_simulation = true
	var entered := _check_nfz_entry(grid, swarm, drone, controller)
	controller.penalize_nfz_entry_in_simulation = false
	if not entered:
		push_error("NFZ penalty mode must allow entry and terminate the shared patrol with -25 reward.")
		quit(1)
		return

	if not _check_rolling_plan(grid, swarm, drone, controller):
		push_error("A rejected extension must preserve the safe prefix, and a blocked commitment must clear it.")
		quit(1)
		return

	for mission in ["coverage", "patrol"]:
		grid.mission = mission
		if not _check_failure(swarm, obstacle, 200.0, "hit_obstacle") or not _check_failure(swarm, teammate, 180.0, "hit_teammate"):
			push_error("Missing shared collision penalty in %s" % mission)
			quit(1)
			return
	print("Passed bounded routes, hazard observations, NFZ blocking and penalties, and shared collision penalties.")
	quit()


func _check_nfz_entry(grid: GridManager, swarm: Node, drone: Node3D, controller: Node) -> bool:
	var start := grid.world_to_grid(drone.global_position)
	if grid.trace_direct_cells(start, Vector3i(-1, 5, 5), true).size() != 0:
		return false
	if grid.trace_direct_cells(start, Vector3i(5, 8, 5), true).size() != 0:
		return false
	controller.set_action({"flight_waypoint": 0})
	for _tick in range(8):
		drone.get_node("Navigator")._physics_process(1.0 / 60.0)
		controller._physics_process(1.0 / 60.0)
		if swarm.swarm_failed:
			break
	if not controller.violated or not controller._is_inside_any_nfz(drone.global_position):
		return false
	for agent in swarm.drones:
		var agent_controller: Node = agent.get_node("AIController3D")
		if not agent_controller.get_done() or agent_controller.get_terminal_info()["hit_nfz"] != (agent == drone):
			return false
		if not is_equal_approx(agent_controller.get_reward(), -25.0 if agent == drone else 0.0):
			return false
	return true


func _check_failure(swarm: Node, collider: Node, magnitude: float, metric: String) -> bool:
	swarm.swarm_failed = false
	swarm.last_failure_reason = ""
	for drone in swarm.drones:
		drone.get_node("AIController3D").reset()
	swarm.drones[0].get_node("AIController3D")._on_drone_collided(collider)
	for index in range(swarm.drones.size()):
		var drone = swarm.drones[index]
		var controller: Node = drone.get_node("AIController3D")
		var expected := magnitude if index == 0 or (metric == "hit_teammate" and drone == collider) else 0.0
		if not is_equal_approx(controller._get_failure_penalty(), expected) or not controller.get_done():
			return false
		if not controller.get_terminal_info()[metric]:
			return false
	return true


func _check_rolling_plan(grid: GridManager, swarm: Node, drone: Node3D, controller: Node) -> bool:
	for agent in swarm.drones:
		agent.get_node("AIController3D").reset()
		agent.reset_flight_state(Vector3(22.5, 22.5, 22.5))
	drone.reset_flight_state(Vector3(5.5, 5.5, 5.5))
	grid.reset_grid()
	controller.configure_actions("trajectory", 20, 3, 1)
	var action := {}
	for i in range(20):
		# Three forward moves followed by seventeen immediate reversals.
		action["step_%02d" % i] = 0 if i < 3 else i % 2
	controller.set_action(action)
	if controller.committed_count != 3 or controller.published_plan.size() != 20:
		return false
	if not is_equal_approx(controller.get_reward(), -0.01) or not is_zero_approx(controller.get_reward()):
		return false
	drone.get_node("Navigator")._physics_process(1.0 / 60.0)
	controller._physics_process(1.0 / 60.0)
	if controller.committed_count != 2 or not controller.is_ready_for_decision():
		return false
	grid.blocked_cells[Vector3i(9, 5, 5)] = true
	controller.set_action(action)
	if controller.committed_count != 2 or not controller.is_ready_for_decision():
		return false
	grid.blocked_cells[Vector3i(7, 5, 5)] = true
	controller.set_action(action)
	if not controller.published_plan.is_empty() or controller.committed_count != 0:
		return false

	# A map update between acceptance and movement must retire both queues
	# without crediting arrival or consuming a second policy action.
	grid.reset_grid()
	controller.set_action(action)
	var start := drone.global_position
	if not controller.executing_mpc_batch:
		return false
	grid.register_blocked_cell(controller.published_plan[0])
	drone.get_node("Navigator")._physics_process(1.0 / 60.0)
	controller._physics_process(1.0 / 60.0)
	if drone.global_position != start or not controller.is_ready_for_decision() or controller._safety_aborts != 1:
		return false
	if not controller.published_plan.is_empty() or not controller.pending_waypoints.is_empty():
		return false
	grid.reset_grid()
	controller.set_action(action)
	if not controller.executing_mpc_batch:
		return false
	swarm.reset_swarm_pos()
	return controller.published_plan.is_empty() and controller.is_ready_for_decision()
