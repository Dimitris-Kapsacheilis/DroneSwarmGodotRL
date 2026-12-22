extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var scene = preload("res://scenes/swarm_test.tscn").instantiate()
	root.add_child(scene)
	scene.configure_training({"mission": "coverage"})
	var grid = scene.get_node("GridManager")
	var cell := Vector3i(-1, -1, -1)
	for x in range(grid.grid_size.x):
		for y in range(grid.grid_size.y):
			for z in range(grid.grid_size.z):
				var candidate := Vector3i(x, y, z)
				if grid.is_cell_strictly_free(candidate):
					cell = candidate
					break
			if cell.x >= 0:
				break
		if cell.x >= 0:
			break
	var valid := cell.x >= 0
	if valid:
		grid.visited_cells.erase(cell)
		grid._collect_discovery = true
		grid._record_sensor_visit(cell, 2)
		grid._record_sensor_visit(cell, 1)
		grid._record_sensor_visit(cell, 1)
		grid._finish_discovery_sample()
		valid = is_equal_approx(grid.take_discovery_credit(1), 0.5)
		valid = valid and is_equal_approx(grid.take_discovery_credit(2), 0.5)
		valid = valid and is_zero_approx(grid.take_discovery_credit(1))
		grid._collect_discovery = true
		grid._record_sensor_visit(cell, 3)
		grid._finish_discovery_sample()
		valid = valid and is_zero_approx(grid.take_discovery_credit(3))
	grid._coverage_frontiers = {
		Vector3i(0, 0, 0): Vector3(0, 0, 0),
		Vector3i(1, 0, 0): Vector3(100, 0, 0),
		Vector3i(2, 0, 0): Vector3(200, 0, 0),
	}
	grid._assignment_frame = -1
	var targets: Array = []
	for drone in scene.get_node("Swarm Controller").drones:
		var target: Vector3 = grid.assigned_frontier(drone.drone_id)
		valid = valid and target.is_finite() and not targets.has(target)
		targets.append(target)
	if valid:
		print("Passed shared discovery attribution and duplicate suppression.")
	else:
		push_error("Discovery attribution failed")
	quit(0 if valid else 1)
