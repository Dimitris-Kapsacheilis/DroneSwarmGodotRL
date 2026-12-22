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

func submit(indices: Array, mode: String = "enforce") -> void:
	var actions := []
	var counts := []
	var ready := []
	for i in range(indices.size()):
		actions.append({"flight_waypoint": indices[i]})
		counts.append(agents[i].fixture_decode_calls)
		ready.append(agents[i].is_ready_for_decision())
	scene.joint_coordinator.dispatch(agents, actions, swarm, scene.get_node("GridManager"), mode)
	for i in range(indices.size()):
		assert(agents[i].fixture_decode_calls == counts[i] + int(ready[i]), "Request was not decoded exactly once")

func run() -> void:
	scene = preload("res://scenes/swarm_test.tscn").instantiate()
	var drone_template = preload("res://scenes/drone.tscn").instantiate()
	drone_template.get_node("AIController3D").set_script(preload("res://training/tests/adjacent_counting_controller.gd"))
	var fixture_drone := PackedScene.new()
	assert(fixture_drone.pack(drone_template) == OK)
	drone_template.free()
	scene.get_node("Swarm Controller").drone_packed_scene = fixture_drone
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

	# Shadow dispatch also decodes every ready request only once.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(15.5, 15.5, 15.5), far])
	scene.adjacent_safety = "shadow"
	for controller in agents:
		controller.adjacent_safety = "shadow"
	submit([0, 2, 6], "shadow")
	await settle()
	assert(not swarm.swarm_failed and agents[0]._started_moves == 1 and agents[1]._started_moves == 1)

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
	assert(scene.joint_coordinator.denied_box_only == 1)
	assert(scene.joint_coordinator.predicted_box_only > 0)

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
	submit([0, 6, 6]) # The busy drone's placeholder must not be decoded.
	await physics_frame
	assert(agents[0]._started_moves == 1)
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

	# The engine can emit transient callbacks for a synchronized X convoy.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(7.5, 5.5, 5.5), far])
	submit([0, 0, 6])
	await settle()
	assert(swarm.drones[0].global_position.distance_to(swarm.drones[1].global_position) >= 1.99)
	assert(not swarm.swarm_failed and swarm.collision_event.is_empty())
	assert(agents[0]._started_moves == 1 and agents[1]._started_moves == 1)
	assert(swarm.ignored_transient_bumpers > 0)

	# Three drones competing for the middle must receive a feasible set.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(7.5, 5.5, 5.5), Vector3(6.5, 7.5, 5.5)])
	submit([0, 1, 3])
	await settle()
	assert(not swarm.swarm_failed)
	assert(agents[0].joint_denials + agents[1].joint_denials + agents[2].joint_denials >= 2)

	# Repeated production decisions give an older request priority over
	# two fresh requests. Restore the same fixture after each completed move.
	var fair_positions := [Vector3(5.5, 7.5, 8.5), Vector3(6.5, 5.5, 9.5), Vector3(6.5, 6.5, 7.5)]
	await setup_case(fair_positions)
	# Tie rotation favors the two younger requests on the second decision.
	scene.joint_coordinator.seed_value = 1
	var first_denied := false
	var eventually_served := false
	for round_index in range(3):
		submit([21, 19, 11])
		if round_index == 0:
			first_denied = agents[0].joint_denials == 1 and agents[1]._started_moves == 1 and agents[2]._started_moves == 1
		if round_index == 1:
			assert(agents[0].joint_denials == 2 and agents[0]._started_moves == 0)
		if agents[0]._started_moves > 0:
			assert(round_index == 2 and scene.joint_coordinator.ages.get(0) == 0)
			eventually_served = true
			break
		await settle()
		await physics_frame
		for i in range(3):
			swarm.drones[i].reset_flight_state(fair_positions[i])
		swarm._collision_positions.clear()
		await settle()
		assert(not swarm.swarm_failed)
	assert(first_denied and eventually_served, "Older feasible request did not receive service")

	# Forced wait and voluntary hold retain the same existing revisit shaping.
	var vertical := [Vector3(5.5, 5.5, 5.5), Vector3(5.5, 6.5, 5.5), far]
	var wait_rewards := []
	for forced in [true, false]:
		await setup_case(vertical)
		var controller = agents[0]
		var cell: Vector3i = scene.get_node("GridManager").world_to_grid(swarm.drones[0].global_position)
		controller.recent_positions.clear()
		controller.recent_positions.append(cell)
		controller.previous_discovered_voxels = scene.get_node("GridManager").visited_cells.size()
		submit([2, 3, 6] if forced else [6, 6, 6])
		wait_rewards.append(controller.get_reward())
		assert(controller._started_moves == 0 and controller._rejected_moves == 0)
		if forced:
			assert(controller.joint_denials == 1 and controller._hold_actions == 0)
		else:
			assert(controller.joint_denials == 0 and controller._hold_actions == 1)
	assert(is_equal_approx(wait_rewards[0], wait_rewards[1]), "Forced wait changed revisit shaping")

	# An already overlapping stationary pair is a distinct infeasible stop.
	await setup_case([Vector3(5.5, 5.5, 5.5), Vector3(8.5, 5.5, 5.5), far])
	swarm.drones[1].reset_flight_state(Vector3(6.5, 5.5, 5.5))
	scene.joint_coordinator.trace_limit = 1
	submit([6, 6, 0])
	assert(swarm.swarm_failed and "Safety infeasible" in swarm.last_failure_reason)
	assert(scene.joint_coordinator.infeasible == 1)
	assert(scene.joint_coordinator.denied_infeasible == 1 and scene.joint_coordinator.denials == 1)
	var trace_metrics: Dictionary = scene.joint_metrics()
	var events = JSON.parse_string(trace_metrics.joint_trace)
	assert(events.size() == 1 and events[0].coordinated_stop)
	assert(not events[0].agents[2].granted and events[0].agents[2].denial_causes.infeasible)
	scene.joint_coordinator.trace_limit = 0

	print("Passed joint conflict physics scenarios")
	quit()
