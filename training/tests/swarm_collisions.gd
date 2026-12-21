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
	var swarm: Node = scene.get_node("Swarm Controller")
	for crossing in [false, true]:
		swarm.reset_environment()
		for i in range(3):
			swarm.drones[i].get_node("AIController3D").reset()
			swarm.drones[i].reset_flight_state(Vector3(5.5 + i * 5, 15.5, 15.5))
		swarm._physics_process(0.0)
		if crossing:
			var start: Vector3 = swarm.drones[0].global_position
			swarm.drones[0].global_position = swarm.drones[1].global_position
			swarm.drones[1].global_position = start
		else:
			swarm.drones[1].global_position = swarm.drones[0].global_position + Vector3.ONE * 0.1
		swarm._physics_process(0.0)
		assert(swarm.swarm_failed, "Overlap or crossing did not end the episode")
		for i in range(3):
			var controller: Node = swarm.drones[i].get_node("AIController3D")
			assert(controller.get_done(), "Shared episode did not terminate")
			assert(controller._get_failure_penalty() == (180.0 if i < 2 else 0.0), "Collision penalty assigned incorrectly")
		swarm.reset_environment()
		assert(not swarm.swarm_failed and swarm._collision_positions.size() == swarm.drones.size(), "Reset retained collision state")
	print("Passed same-voxel and swept drone collisions, shared termination, individual penalties and reset.")
	quit()
