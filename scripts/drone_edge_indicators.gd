extends Control

const MARGIN := 30.0

func _ready() -> void:
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	process_mode = Node.PROCESS_MODE_ALWAYS

func _process(_delta: float) -> void:
	queue_redraw()

func indicator_position(camera: Camera3D, world: Vector3, viewport_size: Vector2) -> Vector2:
	var center := viewport_size * 0.5
	var local := camera.to_local(world)
	var behind := camera.is_position_behind(world)
	var projected := camera.unproject_position(world) if absf(local.z) > 0.001 else center
	if not behind and Rect2(Vector2.ZERO, viewport_size).has_point(projected):
		return Vector2.INF
	var direction := projected - center
	if behind:
		direction = Vector2(local.x, -local.y)
	if direction.is_zero_approx():
		direction = Vector2.DOWN
	var room := (center - Vector2.ONE * MARGIN).max(Vector2.ONE)
	var ratio := maxf(absf(direction.x) / room.x, absf(direction.y) / room.y)
	return center + direction / ratio

func _draw() -> void:
	var camera := get_viewport().get_camera_3d()
	if camera == null:
		return
	var viewport_size := get_viewport_rect().size
	var occupied: Array[Vector2] = []
	for drone in get_tree().get_nodes_in_group("drones"):
		if not drone is Node3D or drone.is_queued_for_deletion():
			continue
		var point := indicator_position(camera, drone.global_position, viewport_size)
		if not point.is_finite():
			continue
		var direction := (point - viewport_size * 0.5).normalized()
		# Stack close indicators inward so all drone numbers remain readable.
		for previous in occupied:
			if point.distance_to(previous) < 38.0:
				point -= direction * 40.0
		occupied.append(point)
		var side := Vector2(-direction.y, direction.x)
		var triangle := PackedVector2Array([point + direction * 13, point - direction * 9 + side * 9, point - direction * 9 - side * 9])
		draw_circle(point - direction * 22, 16, Color(0, 0, 0, 0.9))
		draw_colored_polygon(triangle, drone.drone_color.lightened(0.25))
		draw_polyline(PackedVector2Array([triangle[0], triangle[1], triangle[2], triangle[0]]), Color.BLACK, 2.0, true)
		draw_string(ThemeDB.fallback_font, point - direction * 22 + Vector2(-6, 6), str(drone.drone_id + 1), HORIZONTAL_ALIGNMENT_LEFT, -1, 20, Color.WHITE)
