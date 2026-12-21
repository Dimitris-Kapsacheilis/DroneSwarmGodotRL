extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var camera := Camera3D.new()
	root.add_child(camera)
	camera.current = true
	var overlay := preload("res://scripts/drone_edge_indicators.gd").new()
	root.add_child(overlay)
	for dimensions in [Vector2i(640, 360), Vector2i(1280, 800), Vector2i(600, 1000)]:
		root.size = dimensions
		await process_frame
		for projection in [Camera3D.PROJECTION_PERSPECTIVE, Camera3D.PROJECTION_ORTHOGONAL]:
			camera.projection = projection
			assert(not overlay.indicator_position(camera, Vector3(0, 0, -5), Vector2(dimensions)).is_finite())
			for world in [Vector3(100, 0, -5), Vector3(-100, 0, -5), Vector3(0, 100, -5), Vector3(0, -100, -5), Vector3(0, 0, 5), Vector3(10, 0, 5)]:
				var point: Vector2 = overlay.indicator_position(camera, world, Vector2(dimensions))
				assert(point.is_finite() and Rect2(Vector2.ZERO, Vector2(dimensions)).has_point(point), "Offscreen indicator escaped the viewport")
	print("Passed edge indicators for perspective, orthographic, behind-camera and resized viewports.")
	quit()
