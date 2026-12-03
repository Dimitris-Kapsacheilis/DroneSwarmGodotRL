extends SceneTree

func _initialize() -> void:
	_load_swarm.call_deferred()

func _load_swarm() -> void:
	var grid := GridManager.new()
	grid._total_grid_volume = 8
	grid.obstacle_cells = {Vector3i.ZERO: true, Vector3i.UP: true}
	grid.blocked_cells = {Vector3i.ZERO: true, Vector3i.RIGHT: true}
	grid._update_total_traversable_count()
	assert(grid.total_traversable_cells == 5)
	grid.free()

	var scene := preload("res://scenes/swarm_test.tscn").instantiate()
	var swarm := scene.get_node("Swarm Controller")
	swarm.ready.connect(func() -> void:
		for drone in swarm.drones:
			drone.max_battery = 0.1
	)
	scene.get_node("GridManager/GridLogger").enable_logging = false
	root.add_child(scene)
	current_scene = scene
