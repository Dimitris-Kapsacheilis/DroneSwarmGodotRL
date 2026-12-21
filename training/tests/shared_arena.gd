extends SceneTree

const Arena = preload("res://scripts/airsim/shared_arena.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var bridge := preload("res://scripts/airsim/swarm_bridge.gd")
	var ned: Array = bridge._ned(Vector3(1, 2, 3))
	assert(Vector3(ned[0], ned[1], ned[2]).is_equal_approx(Vector3(-3, 1, -2)))
	assert(is_equal_approx(bridge.make_vehicle("test", Vector3.ZERO, Vector3.RIGHT).yaw, PI / 2))
	assert(is_equal_approx(absf(bridge.make_vehicle("test", Vector3.ZERO, Vector3.BACK).yaw), PI))
	var layout := Arena.read_layout()
	assert(not layout.is_empty() and layout["fingerprint"].length() == 64)
	var viewer = preload("res://scenes/airsim/octomap_viewer.tscn").instantiate()
	viewer.drone_count = 8
	viewer.bridge_url = ""
	root.add_child(viewer)
	assert(viewer.bridge.arena_fingerprint == layout["fingerprint"])
	assert(viewer.spawns.size() == 8)
	_check_routes(viewer.routes, layout)
	assert(Arena.demo_routes(layout, 256).size() == 256)
	_check_boxes(viewer.get_node("SharedArena"), layout)
	root.remove_child(viewer)
	viewer.free()

	var swarm_scene = preload("res://scenes/swarm_test.tscn").instantiate()
	root.add_child(swarm_scene)
	current_scene = swarm_scene
	var manager := swarm_scene.get_node("GridManager") as GridManager
	var spawn_node: Node = swarm_scene.get_node("Obstacles")
	_check_boxes(spawn_node.get_node("SharedArena"), layout)
	assert(not manager.is_cell_strictly_free(Vector3i(19, 3, 10)))
	assert(manager.is_cell_strictly_free(Vector3i(15, 4, 15)))
	var registered := manager.obstacle_cells.size()
	swarm_scene.get_node("Swarm Controller").reset_environment()
	assert(manager.obstacle_cells.size() == registered)
	assert(spawn_node.get_node("SharedArena").get_child_count() == layout["boxes"].size())
	assert(swarm_scene.airsim_bridge == null)
	print("Passed shared arena geometry, safe survey loops, main occupancy and reset.")
	quit()

func _check_boxes(node: Node3D, layout: Dictionary) -> void:
	assert(node.get_child_count() == layout["boxes"].size())
	for descriptor: Dictionary in layout["boxes"]:
		var box := node.get_node(descriptor["id"]) as StaticBody3D
		assert(box.position == Arena.vector(descriptor["center"]))
		assert(box.get_node("CollisionShape3D").shape.size == Arena.vector(descriptor["size"]))
		assert(box.is_in_group("obstacles") == descriptor["obstacle"])

func _check_routes(routes: Array, layout: Dictionary) -> void:
	var occupied_sectors: Array[AABB] = []
	var clearance := Vector3.ONE * 0.75
	var arena := AABB(Vector3.ZERO, Arena.vector(layout["size"]))
	for route: PackedVector3Array in routes:
		assert(route.size() == 4)
		assert(route[0].distance_to(route[2]) >= 6.0)
		var low := route[0].min(route[2]) - clearance
		var high := route[0].max(route[2]) + clearance
		var swept := AABB(low, high - low)
		assert(arena.encloses(swept))
		for box: Dictionary in layout["boxes"]:
			assert(not swept.intersects(Arena.box_bounds(box)))
		for existing in occupied_sectors:
			assert(not swept.intersects(existing))
		occupied_sectors.append(swept)
