extends SceneTree

const Grid = preload("res://scripts/grid_manager.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var grid = Grid.new()
	root.add_child(grid)
	var ok := true
	for size: Vector3i in [Vector3i(24, 24, 24), Vector3i(36, 24, 36), Vector3i(30, 30, 30)]:
		grid.set_extent_before_training(size)
		var last := size - Vector3i.ONE
		ok = ok and grid.world_to_grid(grid.grid_to_world(last)) == last
		ok = ok and not grid.is_within_bounds(size)
		ok = ok and grid.total_traversable_cells == size.x * size.y * size.z
	grid.queue_free()
	if not ok:
		push_error("Forest extent coordinate or volume check failed")
	else:
		print("Passed forest extent checks")
	quit(0 if ok else 1)
