extends SceneTree

var scene
var swarm
var agents := []

func _initialize() -> void:
	run.call_deferred()

func settle() -> void:
	await physics_frame
	await physics_frame

func setup_case(positions: Array) -> void:
	scene.adjacent_safety = "legacy"
	swarm.reset_environment()
	for controller in agents:
		controller.reset()
	await settle()
	for i in range(3):
		swarm.drones[i].reset_flight_state(positions[i])
		swarm.drones[i].get_node("Navigator").flight_speed = 100.0
	swarm._collision_positions.clear()
	await settle()
	assert(not swarm.swarm_failed)
	scene.joint_coordinator.reset_episode()
	scene.adjacent_safety = "enforce"
	for controller in agents:
		controller.adjacent_safety = "enforce"

func submit(indices: Array) -> void:
	var actions := []
	for index in indices:
		actions.append({"flight_waypoint": index})
	scene.joint_coordinator.dispatch(agents, actions, swarm, scene.get_node("GridManager"), "enforce")

func run() -> void:
	scene = preload("res://scenes/swarm_test.tscn").instantiate()
	scene.get_node("Obstacles").spawn_count = 0
	scene.get_node("NoFlyZoneManager").num_zones = 0
	root.add_child(scene)
	current_scene = scene
	swarm = scene.get_node("Swarm Controller")
	await settle()
	scene.get_node("Sync").set_physics_process(false)
	scene.get_node("Sync").macro_actions = true
	scene.get_node("Sync").action_repeat = 1
	Engine.physics_ticks_per_second = 240
	Engine.time_scale = 4
	scene.configure_training({"mission":"coverage", "sensor_shape":"legacy", "action_mode":"adjacent26", "scenario":"open"})
	for drone in swarm.drones:
		agents.append(drone.get_node("AIController3D"))
	var far := Vector3(20.5, 20.5, 20.5)

	# Two requests for the same voxel cannot both start.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(7.5, 5.5, 5.5), far])
	submit([0, 1, 6])
	await physics_frame
	assert(not swarm.swarm_failed)
	assert(agents[0].joint_denials + agents[1].joint_denials >= 1)
	assert(swarm.drones[0].global_position != swarm.drones[1].global_position)

	# A move into bumper overlap with an unmoving peer is denied.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(7.5, 5.5, 5.5), far])
	submit([0, 6, 6])
	await settle()
	assert(not swarm.swarm_failed and swarm.drones[0].global_position == Vector3(5.5, 5.5, 5.5))
	assert(agents[0].joint_denials == 1)

	# Vertical neighbors can move together while maintaining a gap.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(5.5, 6.5, 5.5), far])
	submit([4, 4, 6])
	await settle()
	assert(not swarm.swarm_failed and agents[0]._started_moves == 1 and agents[1]._started_moves == 1)

	# The YZ crossing after a shared -Z move must not pass through each other.
	await setup_case([Vector3(5.5, 5.5, 6.5), Vector3(5.5, 6.5, 6.5), far])
	submit([5, 5, 6])
	await physics_frame
	submit([15, 17, 6])
	await settle()
	assert(not swarm.swarm_failed)
	assert(agents[0].joint_denials + agents[1].joint_denials >= 1)

	# A corner move leaves a real residual and then reaches its exact target.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(15.5, 15.5, 15.5), far])
	submit([19, 6, 6])
	await physics_frame
	assert(swarm.drones[0].get_node("Navigator").has_target)
	await physics_frame
	assert(swarm.drones[0].global_position.is_equal_approx(Vector3(6.5, 6.5, 6.5)))
	assert(not swarm.swarm_failed)

	# In a one-cell passage, opposing requests are both held.
	await setup_case([Vector3(10.5, 10.5, 10.5), Vector3(10.5, 11.5, 10.5), far])
	var grid = scene.get_node("GridManager")
	for y in range(9, 14):
		for z in [9, 11]:
			grid.blocked_cells[Vector3i(10, y, z)] = true
		for x in [9, 11]:
			grid.blocked_cells[Vector3i(x, y, 10)] = true
	submit([2, 3, 6])
	await settle()
	assert(not swarm.swarm_failed)
	assert(agents[0].joint_denials == 1 and agents[1].joint_denials == 1)

	# A safe convoy advances with equal relative velocity.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(5.5, 7.5, 5.5), far])
	submit([2, 2, 6])
	await settle()
	assert(not swarm.swarm_failed and agents[0]._started_moves == 1 and agents[1]._started_moves == 1)

	# The engine can emit a bumper callback for an X convoy despite the
	# synchronized paths remaining two units apart. Keep this regression visible.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(7.5, 5.5, 5.5), far])
	submit([0, 0, 6])
	await settle()
	assert(swarm.drones[0].global_position.distance_to(swarm.drones[1].global_position) >= 1.99)
	assert(swarm.swarm_failed and swarm.collision_event.get("source") in ["bumper-area", "bumper-body"])

	# Three drones competing for the middle must receive a feasible set.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(7.5, 5.5, 5.5), Vector3(6.5, 7.5, 5.5)])
	submit([0, 1, 3])
	await settle()
	assert(not swarm.swarm_failed)
	assert(agents[0].joint_denials + agents[1].joint_denials + agents[2].joint_denials >= 2)

	print("Passed joint conflict physics scenarios")
	quit()
