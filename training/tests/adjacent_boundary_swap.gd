extends SceneTree

var scene
var swarm

func _initialize() -> void:
	run.call_deferred()

func tick() -> void:
	await physics_frame
	await physics_frame

func run() -> void:
	Engine.physics_ticks_per_second = 240
	Engine.time_scale = 4
	scene = preload("res://scenes/swarm_test.tscn").instantiate()
	scene.get_node("Obstacles").spawn_count = 0
	scene.get_node("NoFlyZoneManager").num_zones = 0
	root.add_child(scene)
	current_scene = scene
	scene.get_node("Sync").set_physics_process(false)
	scene.get_node("Sync").macro_actions = true
	scene.get_node("Sync").action_repeat = 1
	swarm = scene.get_node("Swarm Controller")
	await tick()
	scene.get_node("Sync").set_physics_process(false)
	Engine.physics_ticks_per_second = 240
	Engine.time_scale = 4
	scene.configure_training({"mission":"coverage", "sensor_shape":"legacy", "action_mode":"adjacent26", "scenario":"open"})
	var legacy_results := {}
	for mode in ["legacy", "shadow", "enforce"]:
		for permutation in [false, true]:
			scene.adjacent_safety = "legacy"
			swarm.reset_environment()
			for drone in swarm.drones:
				drone.get_node("AIController3D").reset()
			await tick()
			var a = swarm.drones[1 if permutation else 0]
			var b = swarm.drones[0 if permutation else 1]
			a.reset_flight_state(Vector3(29.5, 27.5, 29.5))
			b.reset_flight_state(Vector3(29.5, 28.5, 28.5))
			swarm.drones[2].reset_flight_state(Vector3(4.5, 4.5, 4.5))
			swarm._collision_positions.clear()
			scene.get_node("GridManager").reset_grid()
			await tick()
			for drone in swarm.drones:
				var controller = drone.get_node("AIController3D")
				controller.previous_discovered_voxels = scene.get_node("GridManager").visited_cells.size()
				controller.zero_reward()
			scene.joint_coordinator.reset_episode()
			for drone in swarm.drones:
				drone.get_node("AIController3D").adjacent_safety = mode
			var ca = a.get_node("AIController3D")
			var cb = b.get_node("AIController3D")
			var agents = [cb, ca] if permutation else [ca, cb]
			var first = [{"flight_waypoint":15}, {"flight_waypoint":2}] if permutation else [{"flight_waypoint":2}, {"flight_waypoint":15}]
			for i in range(2):
				agents[i].set_action(first[i])
			await physics_frame
			assert(a.global_position.is_equal_approx(Vector3(29.5, 28.5, 29.5)))
			assert(b.global_position.is_equal_approx(Vector3(29.5, 29.5, 29.5)))
			var pa: Vector3 = a.global_position
			var pb: Vector3 = b.global_position
			var actions = [{"flight_waypoint":3}, {"flight_waypoint":2}] if permutation else [{"flight_waypoint":2}, {"flight_waypoint":3}]
			if mode == "enforce":
				scene.adjacent_safety = "enforce"
				for drone in swarm.drones:
					drone.get_node("AIController3D").adjacent_safety = "enforce"
				scene.joint_coordinator.dispatch(agents, actions, swarm, scene.get_node("GridManager"), mode)
			elif mode == "shadow":
				scene.joint_coordinator.dispatch(agents, actions, swarm, scene.get_node("GridManager"), mode)
			else:
				for i in range(2):
					agents[i].set_action(actions[i])
			await tick()
			print("Case ", mode, " permuted ", permutation, " failed ", swarm.swarm_failed)
			if mode == "enforce":
				scene.adjacent_safety = "enforce"
				assert(not swarm.swarm_failed)
				assert(a.global_position == pa and b.global_position == pb)
				assert(ca.joint_denials == 1 and cb.joint_denials == 1)
				assert(scene.joint_coordinator.denied_same_cell == 2)
				assert(ca._started_moves == 1 and cb._started_moves == 1)
				for repeat in range(2):
					scene.joint_coordinator.dispatch(agents, actions, swarm, scene.get_node("GridManager"), mode)
				assert(scene.joint_coordinator.deadlocks == 1)
				assert(ca.joint_denials == 3 and cb.joint_denials == 3)
				var recovery = [{"flight_waypoint":5}, {"flight_waypoint":3}] if permutation else [{"flight_waypoint":3}, {"flight_waypoint":5}]
				scene.joint_coordinator.dispatch(agents, recovery, swarm, scene.get_node("GridManager"), mode)
				await physics_frame
				assert(not swarm.swarm_failed)
				assert(a.global_position != pa and b.global_position != pb)
			else:
				assert(swarm.swarm_failed)
				var result := [a.global_position, b.global_position, ca._started_moves, cb._started_moves,
					ca._rejected_moves, cb._rejected_moves, ca.get_reward(), cb.get_reward()]
				if mode == "legacy":
					legacy_results[permutation] = result
				else:
					assert(result == legacy_results[permutation], "Shadow changed legacy execution")
	print("Passed boundary swap legacy failure and enforced waits")
	quit()
