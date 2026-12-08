extends SceneTree

func _initialize() -> void:
	_check_trail.call_deferred()

func _check_trail() -> void:
	RenderingServer.set_default_clear_color(Color.BLACK)
	var grid := GridManager.new()
	grid.mission = "patrol"
	grid.show_boundary_lines = false
	grid.heat_decay_seconds = 10.0
	root.add_child(grid)
	grid.set_process(false)
	grid.set_physics_process(false)

	var camera := Camera3D.new()
	camera.projection = Camera3D.PROJECTION_ORTHOGONAL
	camera.size = 9.0
	camera.position = Vector3(6.5, 18.0, 4.0)
	root.add_child(camera)
	camera.look_at(Vector3(6.5, 2.5, 4.0), Vector3.FORWARD)
	camera.make_current()

	var origin := Vector3i(6, 2, 6)
	var near_cell := origin + Vector3i.FORWARD
	var far_cell := origin + Vector3i.FORWARD * 5
	var flank_cell := origin + Vector3i(2, 0, -4)
	grid.drone_visited[0] = {}
	grid._mark_drone_visited_around(0, grid.grid_to_world(origin), Vector3.FORWARD, "cone")
	grid._refresh_drone_trail_mesh(GridManager.HEAT_TRAIL_ID)
	await process_frame
	await RenderingServer.frame_post_draw
	var frame := root.get_texture().get_image()
	var near_pixel := Vector2i(camera.unproject_position(grid.grid_to_world(near_cell)))
	var far_pixel := Vector2i(camera.unproject_position(grid.grid_to_world(far_cell)))
	var initial_near := frame.get_pixelv(near_pixel)
	var initial_far := frame.get_pixelv(far_pixel)
	var flank_pixel := Vector2i(camera.unproject_position(grid.grid_to_world(flank_cell)))
	if initial_near.r <= 0.2 or initial_near.r <= initial_far.r or initial_far.b <= 0.03 or frame.get_pixelv(flank_pixel).get_luminance() <= 0.03:
		push_error("Expected a rendered five-voxel cone with a visible flank: %s %s" % [initial_near, initial_far])
		quit(1)
		return

	# Cool the submitted instances without rebuilding the MultiMesh.
	grid._heat_material.set_shader_parameter("cooling_since_upload", 0.4)
	await process_frame
	await RenderingServer.frame_post_draw
	frame = root.get_texture().get_image()
	var cooled_near := frame.get_pixelv(near_pixel)
	var expired_far := frame.get_pixelv(far_pixel)
	if cooled_near.r >= initial_near.r or cooled_near.r <= 0.03 or expired_far.get_luminance() > 0.02:
		push_error("Expected the near voxel to fade and the far voxel to disappear: %s %s" % [cooled_near, expired_far])
		quit(1)
		return
	print("Passed rendered five-voxel patrol cone, gradient and cooling.")
	quit()
