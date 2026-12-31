extends SceneTree

const Grid = preload("res://scripts/grid_manager.gd")
const Spawner = preload("res://scripts/ObstacleSpawner.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var arena := Node3D.new()
	root.add_child(arena)
	var grid := Grid.new()
	grid.name = "GridManager"
	arena.add_child(grid)
	var spawner := Spawner.new()
	spawner.training_map = "forest"
	spawner.forest_seed = 42
	spawner.randomize_forest_each_episode = false
	arena.add_child(spawner)
	var positions: Array[Vector3] = []
	for tree in spawner.placed_obstacles:
		positions.append(tree.position)
		var top_shape := tree.get_child(tree.get_child_count() - 1) as CollisionShape3D
		var height: float = top_shape.position.y + (top_shape.shape as BoxShape3D).size.y * 0.5
		if height < grid.grid_size.y * grid.cell_size * 0.72 - 0.01 or height > grid.grid_size.y * grid.cell_size * 0.88 + 0.01:
			push_error("Forest tree height outside default range")
			quit(1)
			return
	var count: int = positions.size()
	var valid := count > 20 and grid.obstacle_registry.size() == count and not grid.obstacle_cells.is_empty()
	spawner.reset_obstacles()
	valid = valid and spawner.placed_obstacles.size() == count and grid.obstacle_registry.size() == count
	for i in range(count):
		valid = valid and spawner.placed_obstacles[i].position == positions[i]
	spawner.randomize_forest_each_episode = true
	spawner.reset_forest_sequence(42)
	spawner.reset_obstacles()
	var first := _layout(spawner)
	spawner.reset_obstacles()
	var second := _layout(spawner)
	spawner.reset_forest_sequence(42)
	spawner.reset_obstacles()
	valid = valid and first != second and first == _layout(spawner)
	var model = preload("res://scripts/domain_randomization.gd").new()
	model.map_family_override = "corridor"
	spawner.domain_map = model.map_parameters()
	spawner.domain_map.cluster_fraction = 1.0
	spawner.reset_obstacles()
	for body in spawner.placed_obstacles:
		valid = valid and absf(body.position.z - 15.0) >= spawner.domain_map.corridor_half_width
	if valid:
		print("Passed forest map: %d trees, registered and reproducible" % count)
	else:
		push_error("Forest map registration or reproducibility failed")
	arena.queue_free()
	quit(0 if valid else 1)

func _layout(spawner: ObstacleSpawner) -> Array:
	var result: Array = []
	for tree in spawner.placed_obstacles:
		var shape := tree.get_child(tree.get_child_count() - 1) as CollisionShape3D
		result.append([tree.position, shape.position, (shape.shape as BoxShape3D).size])
	return result
