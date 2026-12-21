extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var drone := preload("res://scenes/drone.tscn").instantiate()
	var grid := GridManager.new()
	root.add_child(grid)
	drone.get_node("Navigator").grid_manager = grid
	drone.drone_id = 0
	drone.drone_color = Color(1.0, 0.2, 0.2)
	root.add_child(drone)
	drone.set_physics_process(false)
	drone.get_node("AIController3D").set_physics_process(false)
	drone.get_node("Navigator").set_physics_process(false)
	var camera := Camera3D.new()
	root.add_child(camera)
	camera.current = true
	var blocker := MeshInstance3D.new()
	blocker.mesh = BoxMesh.new()
	blocker.scale = Vector3(3, 3, 0.3)
	blocker.position.z = 2
	root.add_child(blocker)
	var marker: Label3D = drone.get_node("VisibilityMarker")
	assert(marker.no_depth_test and marker.fixed_size)
	for index in range(3):
		camera.position = [Vector3(0, 0, 6), Vector3(0, 6, 0.1), Vector3(6, 0, 0)][index]
		camera.look_at(Vector3.ZERO)
		await process_frame
		await RenderingServer.frame_post_draw
		root.get_texture().get_image().save_png("res://.godot/drone_visibility_%d.png" % index)
	print("Passed drone marker configuration and rendered three camera angles.")
	quit()
