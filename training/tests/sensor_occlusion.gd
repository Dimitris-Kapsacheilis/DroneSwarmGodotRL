extends SceneTree

const Grid = preload("res://scripts/grid_manager.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var grid := Grid.new()
	grid.grid_size = Vector3i(8, 5, 5)
	grid.show_boundary_lines = false
	grid.mission = "patrol"
	grid.sensor_radius = 6.0
	root.add_child(grid)
	grid.set_physics_process(false)
	var origin := Vector3(1.5, 2.5, 2.5)
	var wall := Vector3i(3, 2, 2)
	var behind := Vector3i(5, 2, 2)
	var near := Vector3i(2, 2, 2)
	grid.register_obstacle(wall)
	var valid := grid.total_traversable_cells == 8 * 5 * 5 - 1
	valid = valid and grid.sensor_line_of_sight(origin, near)
	valid = valid and not grid.sensor_line_of_sight(origin, behind)
	valid = valid and grid.sensor_line_of_sight(origin, wall, true)
	valid = valid and not grid.sensor_line_of_sight(origin, behind, true)
	grid._ensure_drone_registered(0, Color.WHITE)
	for shape in ["cone", "box", "legacy"]:
		grid.clear_sensor_history()
		grid._mark_drone_visited_around(0, origin, Vector3.RIGHT, shape)
		valid = valid and grid.visited_cells.has(near)
		valid = valid and not grid.visited_cells.has(wall) and not grid.visited_cells.has(behind)
		valid = valid and not grid.patrol_heat.cells.has(behind)
	grid.unregister_obstacle(wall)
	valid = valid and grid.sensor_line_of_sight(origin, behind)
	grid.mission = "coverage"
	grid.reset_grid()
	grid.register_obstacle(wall)
	grid._ensure_drone_registered(0, Color.WHITE)
	grid._mark_drone_visited_around(0, origin, Vector3.RIGHT, "cone")
	valid = valid and grid.visited_cells.has(near) and not grid.visited_cells.has(behind) and not grid.visited_cells.has(wall)
	for shape in ["legacy", "box", "cone"]:
		grid.clear_sensor_history()
		grid._ensure_drone_registered(0, Color.WHITE)
		grid._mark_drone_visited_around(0, origin, Vector3.RIGHT, shape)
		valid = valid and not grid.visited_cells.has(behind)
		grid.unregister_obstacle(wall)
		grid._mark_drone_visited_around(0, origin, Vector3.RIGHT, shape)
		valid = valid and grid.visited_cells.has(behind)
		grid.register_obstacle(wall)
	if valid:
		print("Passed sensor occlusion and free voxel accounting")
	else:
		push_error("Sensor occlusion test failed")
	grid.queue_free()
	quit(0 if valid else 1)
