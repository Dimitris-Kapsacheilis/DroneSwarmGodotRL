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
	drone.reset_flight_state(Vector3(7.5, 15.5, 15.5))
	swarm.recovery_home[0] = Vector3i(5, 15, 15)
	grid.visited_cells[Vector3i(7, 15, 15)] = true
	grid.visited_cells[Vector3i(6, 15, 15)] = true
	grid.visited_cells[Vector3i(5, 15, 15)] = true
	swarm.begin_recovery(0)
	assert(swarm.is_recovering())
	for tick in range(12):
		swarm._recovery_tick()
		drone.get_node("Navigator")._physics_process(1.0 / 60.0)
		if swarm.swarm_failed:
			break
	assert(swarm.last_failure_reason == "Recovery Completed")
	assert(swarm.recovery_moves == 2)
	swarm.reset_environment()
	assert(not swarm.is_recovering() and swarm.recovery_moves == 0)
	drone.reset_flight_state(Vector3(7.5, 15.5, 15.5))
	swarm.recovery_home[0] = Vector3i(5, 15, 15)
	grid.visited_cells.clear()
	swarm.begin_recovery(0)
	for tick in range(120):
		swarm._recovery_tick()
	assert(swarm.last_failure_reason == "Recovery Unreachable")
	print("Passed recovery execution checks")
	quit()
