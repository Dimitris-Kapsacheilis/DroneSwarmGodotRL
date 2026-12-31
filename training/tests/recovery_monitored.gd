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
	while not scene.get_node("Sync").initialized:
		await process_frame
	scene.adjacent_safety = "enforce"
	var swarm = scene.get_node("Swarm Controller")
	var grid = scene.get_node("GridManager")
	for drone in swarm.drones:
		drone.get_node("AIController3D").adjacent_safety = "enforce"
	var start: Vector3i = grid.world_to_grid(swarm.drones[0].global_position)
	var direction := Vector3i.ZERO
	for option: Vector3i in [Vector3i.RIGHT, Vector3i.LEFT, Vector3i.UP, Vector3i.DOWN, Vector3i.FORWARD, Vector3i.BACK]:
		var goal := start + option * 2
		if not grid.is_within_bounds(goal):
			continue
		var goal_pos: Vector3 = grid.grid_to_world(goal)
		if swarm.drones.slice(1).all(func(peer): return peer.global_position.distance_to(goal_pos) > 5.0):
			direction = option
			break
	assert(direction != Vector3i.ZERO)
	swarm.recovery_home[0] = start + direction * 2
	for step in range(3):
		grid.visited_cells[start + direction * step] = true
	swarm.begin_recovery(0)
	for tick in range(120):
		await physics_frame
		if swarm.swarm_failed:
			break
	assert(swarm.last_failure_reason == "Recovery Completed", "Expected monitored recovery completion, got " + swarm.last_failure_reason)
	assert(swarm.recovery_moves == 2)
	assert(swarm.collision_event.is_empty())
	print("Passed monitored recovery checks")
	quit()
