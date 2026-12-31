extends SceneTree

const Grid = preload("res://scripts/grid_manager.gd")
const Animal = preload("res://scripts/maps/wildlife.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var arena := Node3D.new()
	root.add_child(arena)
	var grid := Grid.new()
	arena.add_child(grid)
	var animals: Array[Node3D] = []
	for kind in ["bird", "squirrel", "deer"]:
		var animal = Animal.new()
		animal.setup(kind, Vector3(12, 4, 12), 0.7, Vector3(30, 30, 30))
		arena.add_child(animal)
		animal.set_voxel_grid(grid)
		animals.append(animal)
		assert(animal.get_children().filter(func(n): return n is CollisionShape3D).size() > 1)
		assert(animal.get_children().filter(func(n): return n is CollisionShape3D).size() <= 3)
	assert(not grid.dynamic_obstacle_cells.is_empty())
	var initial_count: int = grid.total_traversable_cells
	var history_cell: Vector3i = grid.dynamic_obstacle_cells.keys()[0]
	grid.visited_cells[history_cell] = true
	var first: Node3D = animals[0]
	var cached_bounds: Array = grid._dynamic_voxel_bounds[first.get_instance_id()].duplicate(true)
	grid.update_dynamic_obstacle(first)
	assert(grid._dynamic_voxel_bounds[first.get_instance_id()] == cached_bounds)
	var previous: Dictionary = grid._dynamic_obstacle_registry[first.get_instance_id()].duplicate()
	first._physics_process(1.0)
	var updated: Dictionary = grid._dynamic_obstacle_registry[first.get_instance_id()]
	assert(previous != updated, "Moving wings and body must update occupied voxels")
	assert(grid.total_traversable_cells == initial_count, "Wildlife must preserve the mission denominator")
	assert(grid.visited_cells.has(history_cell), "Wildlife must preserve previous visits")
	for animal in animals:
		animal.free()
	assert(grid.dynamic_obstacle_cells.is_empty(), "Removing animals must clear dynamic occupancy")
	assert(grid._dynamic_obstacle_registry.is_empty())
	arena.queue_free()
	print("Passed wildlife body-part voxel updates and cleanup")
	quit()
