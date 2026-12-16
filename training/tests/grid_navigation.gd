extends SceneTree

const Navigator = preload("res://scripts/navigator.gd")

var failures: Array[String] = []


func _initialize() -> void:
	_run.call_deferred()


func _check(condition: bool, message: String) -> void:
	if not condition:
		failures.append(message)
		push_error(message)


func _run() -> void:
	var world := Node3D.new()
	world.name = "Swarm Test"
	root.add_child(world)
	var grid := GridManager.new()
	grid.name = "GridManager"
	grid.show_boundary_lines = false
	world.add_child(grid)
	_check_paths(grid)
	_check_navigation(world, grid)
	_check_geometry(world, grid)
	_check_spawner(world, grid)
	_check_sampling_clock()
	_check_fine_grid()
	_check_coverage(grid)
	_check_empty_world()
	_check_long_route()
	if failures.is_empty():
		print("Passed voxel geometry, path consistency, navigation, coverage and empty-grid checks.")
	quit(0 if failures.is_empty() else 1)


func _check_paths(grid: GridManager) -> void:
	var start := Vector3i.ZERO
	var end := Vector3i(2, 1, 0)
	var reverse := grid.trace_direct_cells(end, start)
	reverse.reverse()
	_check(grid.trace_direct_cells(start, end) == reverse, "Reverse tracing chose a different set of cells")
	grid.register_blocked_cell(Vector3i.RIGHT)
	_check(not grid.is_straight_path_safe(start, Vector3i(1, 1, 0)), "Straight path check allowed a blocked corner")
	_check(grid.is_straight_path_hazardous(start, Vector3i.ONE), "3D corner hazard was missed")
	_check(grid.find_path(start, Vector3i.RIGHT).is_empty(), "A* substituted a different destination")
	var detour := grid.find_path(start, end)
	_check(detour.size() == 4 and detour[-1] == grid.grid_to_world(end), "A* failed to find a valid detour")
	grid.reset_grid()


func _check_navigation(world: Node3D, grid: GridManager) -> void:
	var drone := Node3D.new()
	world.add_child(drone)
	var nav := Navigator.new()
	drone.add_child(nav)
	nav.flight_speed = 1.0
	for direction in [Vector3i.LEFT, Vector3i.RIGHT]:
		var origin := Vector3i(3, 3, 3)
		var dest: Vector3i = origin + direction
		drone.global_position = grid.grid_to_world(origin)
		nav.reset_rl_stats()
		_check(nav.start_direct_segment(dest), "Valid adjacent step rejected")
		nav._physics_process(0.5)
		_check(nav.has_target, "Waypoint completed half a cell early going %s" % direction)
		nav._physics_process(0.5)
		_check(not nav.has_target and drone.global_position == grid.grid_to_world(dest), "Waypoint missed its center")
	var start := drone.global_position
	var next := grid.world_to_grid(start) + Vector3i.UP
	_check(nav.start_direct_segment(next), "Valid step rejected before a map update")
	grid.register_blocked_cell(next)
	nav._physics_process(1.0)
	_check(drone.global_position == start and not nav.has_target, "Drone entered a cell blocked after dispatch")
	grid.reset_grid()
	var previous := grid.cell_size
	grid.cell_size = 0.25
	drone.global_position = grid.grid_to_world(Vector3i.ONE)
	nav.reset_rl_stats()
	var goals: Array[Vector3i] = [Vector3i(2, 1, 1), Vector3i(2, 2, 1)]
	_check(nav.set_trajectory_batch(goals, 2), "Two-leg path rejected")
	var invalid: Array[Vector3i] = [Vector3i(3, 1, 1), Vector3i(-1, 1, 1)]
	_check(not nav.set_trajectory_batch(invalid, 2) and nav.has_target and nav.current_path.size() == 2,
		"Rejected replacement discarded the existing batch")
	for cell in goals:
		nav._physics_process(0.125)
		_check(nav.has_target, "Fractional-size cell was skipped")
		nav._physics_process(0.125)
		_check(drone.global_position == grid.grid_to_world(cell), "Turn missed the voxel center")
	_check(not nav.has_target and nav.actions_taken == 1, "Incorrect completed batch state")
	grid.cell_size = previous
	drone.free()


func _check_geometry(world: Node3D, grid: GridManager) -> void:
	var obstacle := StaticBody3D.new()
	world.add_child(obstacle)
	var collision := CollisionShape3D.new()
	collision.name = "CollisionShape3D"
	obstacle.add_child(collision)
	var box := BoxShape3D.new()
	box.size = Vector3(4, 4, 4)
	collision.shape = box
	obstacle.position = Vector3(5, 5, 5)
	collision.position = Vector3(2, 0, 0)
	collision.scale = Vector3.ONE * 0.5
	grid.register_obstacle(obstacle)
	_check(grid.obstacle_cells.size() == 8 and grid.obstacle_cells.has(Vector3i(7, 5, 5))
		and not grid.obstacle_cells.has(Vector3i(5, 5, 5)), "Box size, offset or exclusive upper face ignored")
	var sphere := SphereShape3D.new()
	sphere.radius = 0.1
	collision.shape = sphere
	collision.scale = Vector3.ONE
	collision.position = Vector3.ZERO
	grid.register_obstacle(obstacle)
	_check(grid.obstacle_cells.size() == 8 and grid.obstacle_cells.has(Vector3i(4, 4, 4)),
		"Small sphere on a voxel corner disappeared")
	grid.register_obstacle(Vector3i(4, 4, 4))
	obstacle.free()
	_check(grid.obstacle_registry.is_empty() and grid.obstacle_cells.size() == 1,
		"Leaving node kept stale cells or removed another owner")
	grid.unregister_obstacle(Vector3i(4, 4, 4))

	var zones := preload("res://scripts/no_fly_zone_manager.gd").new()
	zones.name = "NoFlyZoneManager"
	zones.num_zones = 0
	zones.min_height = 1.75
	zones.max_height = 3.0
	world.add_child(zones)
	zones.instantiate_zone(Rect2(1, 1, 1, 1))
	grid.reset_grid()
	_check(grid.nfz_cells.size() == 1 and grid.nfz_cells.has(Vector3i(1, 2, 1)), "NFZ height disagrees with voxel centers")
	zones.free()
	grid.reset_grid()


func _check_spawner(world: Node3D, grid: GridManager) -> void:
	var spawner := ObstacleSpawner.new()
	spawner.spawn_count = 0
	spawner.ground_static_scene = preload("res://scenes/static_ground_obstacle.tscn")
	grid.cell_size = 0.5
	world.add_child(spawner)
	_check(spawner.spawn_box_size == Vector3.ONE * 15, "Spawner used cell count as world size")
	var external := Node3D.new()
	world.add_child(external)
	external.add_to_group("obstacles")
	spawner.reset_obstacles()
	_check(external.is_inside_tree() and not external.is_queued_for_deletion(), "Spawner removed a foreign obstacle")
	external.free()
	spawner.free()
	grid.cell_size = 1.0


func _check_sampling_clock() -> void:
	var grid := GridManager.new()
	grid.show_boundary_lines = false
	grid.mission = "patrol"
	grid.heat_sample_seconds = 0.1
	root.add_child(grid)
	grid._physics_process(0.06) # Initial scan
	for i in range(5):
		grid._physics_process(0.06)
	_check(is_equal_approx(grid.patrol_heat.elapsed, 0.36),
		"Patrol sampling discarded partial ticks and drifted from the requested period")
	grid.free()


func _check_fine_grid() -> void:
	var grid := GridManager.new()
	grid.grid_size = Vector3i(3, 3, 3)
	grid.cell_size = 0.001
	grid.show_boundary_lines = false
	root.add_child(grid)
	grid.drone_visited[0] = {}
	var origin := grid.grid_to_world(Vector3i.ONE)
	grid.sensor_radius = 0.0001
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "legacy")
	_check(grid.visited_cells.size() == 1, "Small-radius scan did not isolate the center")
	grid.sensor_radius = 3.0
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "box")
	_check(grid.visited_cells.size() == 27 and grid.drone_visited[0][Vector3i.ONE] == 1,
		"Large scan missed an edge cell or double-counted the stationary center")
	grid.free()


func _check_coverage(grid: GridManager) -> void:
	grid.sensor_radius = 1.0
	grid.drone_visited[0] = {}
	var origin := grid.grid_to_world(Vector3i.ONE)
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "legacy")
	grid.register_blocked_cell(Vector3i.ONE)
	grid.unregister_blocked_cell(Vector3i.ONE)
	grid._mark_drone_visited_around(0, origin, Vector3.FORWARD, "legacy")
	_check(grid.visited_cells.has(Vector3i.ONE), "Stationary sensor failed to rescan a reopened voxel")
	grid.clear_sensor_history()
	grid.sensor_radius = 0.1
	var far := Vector3i(21, 21, 21)
	grid._mark_drone_visited_around(0, grid.grid_to_world(far), Vector3.FORWARD, "legacy")
	var frontiers := grid.get_frontier_centroids(1, grid.grid_to_world(far))
	_check(frontiers.size() == 1 and frontiers[0].distance_to(grid.grid_to_world(far)) == 1.0,
		"Coverage missed a frontier away from the coarse patrol lattice")
	var close := Vector3i(1, 1, 1)
	grid._mark_drone_visited_around(0, grid.grid_to_world(close), Vector3.FORWARD, "legacy")
	var target := far + Vector3i.LEFT
	var observer := grid.grid_to_world(target)
	_check(grid.get_frontier_centroids(1, observer) == [observer], "Nearest frontier was lost to scan order")
	grid.register_blocked_cell(target)
	_check(grid.get_frontier_centroids(1, observer) != [observer], "Blocked frontier stayed visible")
	grid.unregister_blocked_cell(target)
	_check(grid.get_frontier_centroids(1, observer) == [observer], "Reopened frontier missing")
	grid.register_blocked_cell(far)
	_check(grid.get_frontier_centroids(1, observer)[0].distance_to(grid.grid_to_world(close)) == 1.0,
		"Erased visit left a stale frontier")
	grid.reset_grid()


func _check_empty_world() -> void:
	var grid := GridManager.new()
	grid.grid_size = Vector3i.ONE
	grid.mission = "patrol"
	grid.show_boundary_lines = false
	root.add_child(grid)
	grid.register_blocked_cell(Vector3i.ZERO)
	grid._physics_process(0.1)
	_check(grid.total_traversable_cells == 0 and grid.get_coverage_percentage() == 0.0
		and grid.patrol_heat.heat_percent == 0.0 and grid.patrol_heat.score_integral == 0.0,
		"Fully blocked world reported a spare voxel or invalid heat")
	grid.free()


func _check_long_route() -> void:
	var grid := GridManager.new()
	grid.grid_size = Vector3i(2502, 1, 1)
	grid.show_boundary_lines = false
	root.add_child(grid)
	var route := grid.find_path(Vector3i.ZERO, Vector3i(2501, 0, 0))
	_check(route.size() == 2502, "A* truncated a reachable route at its fixed search limit")
	grid.free()
