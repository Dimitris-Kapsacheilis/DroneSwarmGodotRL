extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var scene := preload("res://scenes/swarm_test.tscn").instantiate()
	scene.get_node("Obstacles").training_map = "standard"
	scene.get_node("Obstacles").spawn_count = 0
	scene.get_node("NoFlyZoneManager").num_zones = 0
	root.add_child(scene)
	current_scene = scene
	var swarm = scene.get_node("Swarm Controller")
	var grid = scene.get_node("GridManager")
	var drone = swarm.drones[0]
	var nav = drone.get_node("Navigator")
	drone.reset_flight_state(Vector3(7.5, 2.5, 15.5))
	swarm.recovery_home[0] = Vector3i(5, 2, 15)
	for x in range(5, 8):
		grid.visited_cells[Vector3i(x, 2, 15)] = true
	for y in range(3):
		grid.visited_cells[Vector3i(5, y, 15)] = true
	swarm.begin_recovery(0, true)
	for tick in range(1200):
		swarm._recovery_tick()
		nav._physics_process(1.0 / 60.0)
		if swarm.swarm_failed:
			break
	assert(swarm.last_failure_reason == "Recovery Landed", "Expected landing, got " + swarm.last_failure_reason)
	assert(nav.landed and nav.landing_approach, "Motors disabled after stable touchdown")
	assert(drone.global_position.distance_to(Vector3(5.5, 0.5, 15.5)) < 0.25)
	var touchdown: Vector3 = drone.global_position
	nav._physics_process(1.0 / 60.0)
	assert(drone.global_position == touchdown, "Landed vehicle stays on pad")
	assert(not nav.start_direct_segment(Vector3i(6, 0, 15)), "Landed vehicle rejects flight")
	drone.reset_flight_state(Vector3(7.5, 2.5, 15.5))
	assert(not nav.landed and not nav.landing_approach, "Reset rearms simulated vehicle")
	var model = preload("res://scripts/domain_randomization.gd").new()
	model.enabled = true
	model.clean_fraction = 0.0
	model.sources = ["motion", "wind"]
	model.reset(42, 1, 3)
	model.known = grid.visited_cells.duplicate()
	drone.domain_model = model
	nav.domain_model = model
	swarm.swarm_failed = false
	swarm.last_failure_reason = ""
	swarm.begin_recovery(0, true)
	for tick in range(12001):
		model.tick = tick
		swarm._recovery_tick()
		nav._physics_process(1.0 / 60.0)
		if swarm.swarm_failed:
			break
	assert(swarm.last_failure_reason == "Recovery Landed", "Randomized motion landing failed: " + swarm.last_failure_reason)
	assert(nav.landed, "Randomized motion must shut down after touchdown")
	print("Passed landing recovery checks")
	quit()
