extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var arena := Node3D.new()
	root.add_child(arena)
	var grid := GridManager.new()
	arena.add_child(grid)
	for shape in [SphereShape3D.new(), CapsuleShape3D.new()]:
		var body := Node3D.new()
		var collision := CollisionShape3D.new()
		collision.shape = shape
		body.add_child(collision)
		arena.add_child(body)
		body.position = Vector3(5, 5, 5)
		grid.update_dynamic_obstacle(body)
		assert(not grid.dynamic_obstacle_cells.is_empty(), "Moving shapes must occupy voxels")
		var before: Dictionary = grid._dynamic_obstacle_registry[body.get_instance_id()].duplicate()
		body.position = Vector3(12, 12, 12)
		grid.update_dynamic_obstacle(body)
		assert(before != grid._dynamic_obstacle_registry[body.get_instance_id()], "Moving shape occupancy must update")
		body.free()
		assert(grid.dynamic_obstacle_cells.is_empty(), "Removing the shape must clear occupancy")
	var mover = preload("res://scripts/maps/moving_box.gd").new()
	mover.setup(Vector3(10, 10, 10), Vector3.RIGHT, 2.0, 1.0, 0.0, Vector3.ONE, true)
	arena.add_child(mover)
	assert(mover.get_node("CollisionShape3D").shape is SphereShape3D, "Mixed encounters must support spheres")
	grid.update_dynamic_obstacle(mover)
	assert(not grid.dynamic_obstacle_cells.is_empty(), "Sphere mover must occupy voxels")
	mover.free()
	print("Passed generic moving sphere and capsule voxel checks")
	arena.queue_free()
	quit()
