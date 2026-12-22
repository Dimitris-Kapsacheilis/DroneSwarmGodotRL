extends SceneTree

class CollisionFixture extends Node:
	var swarm: Node
	var ticks := 0
	func _physics_process(_delta: float) -> void:
		ticks += 1
		if ticks % 3 == 0:
			swarm.drones[1].global_position = swarm.drones[0].global_position

class BumperSuccessFixture extends Node:
	var scene: Node
	var injected := false
	var original_episode := -1
	func _physics_process(_delta: float) -> void:
		var sync = scene.get_node("Sync")
		var swarm = scene.get_node("Swarm Controller")
		if injected:
			if swarm.episode_id != original_episode:
				for drone in swarm.drones:
					drone.get_node("AIController3D").coverage_threshold = 95.0
			return
		if not sync.connected or not sync.need_to_send_obs:
			return
		injected = true
		original_episode = swarm.episode_id
		var positions = [Vector3(5.5, 5.5, 5.5), Vector3(7.5, 5.5, 5.5), Vector3(20.5, 20.5, 20.5)]
		for i in range(3):
			var drone = swarm.drones[i]
			drone.reset_flight_state(positions[i])
			drone.get_node("AIController3D").coverage_threshold = 0.0
			swarm._collision_positions[drone.get_instance_id()] = positions[i]
		var navigator = swarm.drones[0].get_node("Navigator")
		assert(navigator.start_direct_segment(Vector3i(6, 5, 5)))

func _initialize() -> void:
	_load_swarm.call_deferred()

func _load_swarm() -> void:
	var grid := GridManager.new()
	grid._total_grid_volume = 8
	grid.obstacle_cells = {Vector3i.ZERO: true, Vector3i.UP: true}
	grid.blocked_cells = {Vector3i.ZERO: true, Vector3i.RIGHT: true}
	grid.nfz_cells = {Vector3i.ZERO: true, Vector3i.RIGHT: true, Vector3i.BACK: true}
	grid._update_total_traversable_count()
	assert(grid.total_traversable_cells == 4)
	assert(not grid.is_cell_strictly_free(Vector3i.BACK))
	assert(grid.is_cell_strictly_free(Vector3i.BACK, true))
	grid.patrol_heat.add_heat(Vector3i.ONE, 0.5, grid.heat_decay_seconds)
	grid.patrol_heat.add_heat(Vector3i(0, 1, 1), 0.25, grid.heat_decay_seconds)
	grid.patrol_heat.update_percentage(grid.total_traversable_cells)
	assert(is_equal_approx(grid.get_warm_voxel_percentage(), 50.0))
	assert(is_equal_approx(grid.patrol_heat.heat_percent, 18.75))
	grid.free()
	_check_patrol_sensor()

	var scene := preload("res://scenes/swarm_test.tscn").instantiate()
	var swarm := scene.get_node("Swarm Controller")
	var flags := OS.get_cmdline_args() + OS.get_cmdline_user_args()
	var local_step_fixture := "--local-step-fixture" in flags
	var shared_failure_fixture := "--shared-failure-fixture" in flags
	if local_step_fixture:
		swarm.random_spawn = false
		swarm.default_spawn_position = Vector3(0.5, 15.5, 15.5)
		swarm.min_drone_spawn_distance = 8.0
	swarm.ready.connect(func() -> void:
		for drone in swarm.drones:
			if shared_failure_fixture:
				if drone.drone_id == 0:
					drone.max_battery = 0.1
			elif not local_step_fixture:
				drone.max_battery = 0.1
	)
	root.add_child(scene)
	current_scene = scene
	if "--bumper-success-fixture" in flags:
		var fixture := BumperSuccessFixture.new()
		fixture.scene = scene
		fixture.process_physics_priority = -50
		scene.add_child(fixture)
	if "--collision-fixture" in flags:
		var fixture := CollisionFixture.new()
		fixture.swarm = swarm
		fixture.process_physics_priority = 80
		scene.add_child(fixture)

func _check_patrol_sensor() -> void:
	var grid := GridManager.new()
	root.add_child(grid)
	grid.mission = "patrol"
	assert(is_equal_approx(grid.heat_decay_seconds, 300.0))
	grid.patrol_heat.add_heat(Vector3i.ZERO, 1.0, grid.heat_decay_seconds)
	grid.patrol_heat.advance(100.0, grid.heat_decay_seconds, 27000)
	assert(is_equal_approx(grid.patrol_heat.mean_cold_percent(), 100.0 * (1.0 - 1.0 / 27000)))
	assert(is_equal_approx(grid.patrol_heat.get_heat(Vector3i.ZERO, grid.heat_decay_seconds), 2.0 / 3.0))
	grid.patrol_heat.advance(200.0, grid.heat_decay_seconds, 27000)
	assert(grid.patrol_heat.cells.is_empty())
	grid.patrol_heat.reset()
	grid.heat_decay_seconds = 10.0
	grid.sensor_radius = 4.0
	grid.drone_visited[0] = {}
	var center := Vector3i(6, 6, 6)
	var origin := grid.grid_to_world(center)
	var near := center + Vector3i.FORWARD
	var far := center + Vector3i.FORWARD * 5
	var behind := center + Vector3i.BACK
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "cone")
	var near_heat := grid.patrol_heat.get_heat(near, 10.0)
	var far_heat := grid.patrol_heat.get_heat(far, 10.0)
	assert(near_heat > grid.patrol_heat.get_heat(far, 10.0) and grid.patrol_heat.get_heat(far, 10.0) > 0.0)
	assert(grid.patrol_heat.cells.has(center + Vector3i(2, 0, -4)))
	assert(not grid.patrol_heat.cells.has(center + Vector3i.FORWARD * 6))
	assert(grid.patrol_heat.get_heat(behind, 10.0) == 0.0)
	grid.patrol_heat.advance(5.0, 10.0, 27000)
	assert(grid.patrol_heat.get_heat(near, 10.0) < near_heat)
	assert(grid.patrol_heat.get_heat(far, 10.0) == 0.0)
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "cone")
	assert(is_equal_approx(grid.patrol_heat.get_heat(near, 10.0), near_heat))
	grid.patrol_heat.reset()
	grid.heat_distance_falloff = 2.0
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "cone")
	assert(is_equal_approx(grid.patrol_heat.get_heat(far, 10.0), far_heat * far_heat))
	grid.patrol_heat.reset()
	grid.heat_distance_falloff = 0.0
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "cone")
	assert(is_equal_approx(grid.patrol_heat.get_heat(far, 10.0), 1.0))
	grid.patrol_heat.reset()
	grid.heat_distance_falloff = 1.0
	var corner := center + Vector3i(3, 3, 3)
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "legacy")
	assert(grid.patrol_heat.get_heat(corner, 10.0) == 0.0)
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "box")
	assert(grid.patrol_heat.get_heat(corner, 10.0) > 0.0)
	grid.reset_grid()
	assert(grid.patrol_heat.cells.is_empty() and grid.patrol_heat.score_integral == 0.0)
	var start := Vector3i(2, 2, 2)
	var finish := start + Vector3i(2, 0, 2)
	assert(grid.trace_direct_cells(start, finish).size() == 3)
	grid.blocked_cells[start + Vector3i.RIGHT] = true
	assert(grid.trace_direct_cells(start, finish).is_empty())
	grid.free()
