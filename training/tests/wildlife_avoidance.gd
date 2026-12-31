extends SceneTree

const Animal = preload("res://scripts/maps/wildlife.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var scene = load("res://scenes/swarm_test.tscn").instantiate()
	scene.get_node("Obstacles").spawn_count = 0
	scene.get_node("NoFlyZoneManager").num_zones = 0
	root.add_child(scene)
	current_scene = scene
	var grid = scene.get_node("GridManager")
	var swarm = scene.get_node("Swarm Controller")
	var drone = swarm.drones[0]
	var ai = drone.get_node("AIController3D")
	ai.configure_actions("adjacent26", 1, 1, 1)
	drone.reset_flight_state(Vector3(4.5, 5.5, 5.5))
	swarm.drones[1].reset_flight_state(Vector3(20.5, 20.5, 20.5))
	swarm.drones[2].reset_flight_state(Vector3(25.5, 20.5, 20.5))
	var bird = Animal.new()
	bird.setup("bird", Vector3(1.5, 5.5, 5.5), 0.0, Vector3(30, 30, 30))
	scene.add_child(bird)
	bird.set_voxel_grid(grid)
	bird.velocity = Vector3.RIGHT
	# Three closer static centers would otherwise hide the moving hazard.
	var decoys: Array[Node3D] = []
	for i in range(3):
		var decoy := Node3D.new()
		scene.add_child(decoy)
		decoy.add_to_group("obstacles")
		decoy.position = Vector3(4.5, 5.5 + 0.2 * (i + 1), 5.5)
		decoys.append(decoy)
	var obs: Array[float] = ai.get_obs().obs
	var offset: int = 11 + ai.max_tracked_frontiers * 3 + ai.max_tracked_nfz * 3
	assert(is_equal_approx(obs[offset], 1.0 / ai.max_distance_reference),
		"Nearby wildlife must remain visible among static obstacles")
	for decoy in decoys:
		decoy.free()
	var before: int = ai._rejected_moves
	ai.set_action({"flight_waypoint": 0}) # +X enters the bird's voxel.
	assert(ai._rejected_moves > before and not drone.get_node("Navigator").has_target,
		"An occupied wildlife destination must be rejected")
	ai._on_drone_collided(bird)
	assert(ai.get_terminal_info().hit_wildlife, "Wildlife contact must be reported")
	print("Passed wildlife avoidance observation, blocked move and contact metrics")
	scene.queue_free()
	quit()
