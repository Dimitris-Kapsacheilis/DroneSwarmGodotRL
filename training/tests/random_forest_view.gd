extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var scene = load("res://scenes/swarm_test.tscn").instantiate()
	root.add_child(scene)
	current_scene = scene
	var swarm = scene.get_node("Swarm Controller")
	assert(scene.is_random_forest_view(), "Pass -- --random-forest")
	assert(swarm.drones.size() == 3)
	var starts: Array[Vector3] = []
	var moved := [false, false, false]
	for drone in swarm.drones:
		starts.append(drone.global_position)
	for tick in range(150):
		await physics_frame
		for i in range(3):
			moved[i] = moved[i] or swarm.drones[i].global_position.distance_to(starts[i]) > 0.1
	assert(moved[0] and moved[1] and moved[2], "All three real drones should move")
	assert(not scene.get_node("GridManager").dynamic_obstacle_cells.is_empty())
	print("Passed random forest view: three drones moved with live wildlife voxels")
	scene.queue_free()
	quit()
