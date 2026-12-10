extends RefCounted

const LAYOUT := "res://scenes/airsim/shared_arena.json"

static func read_layout() -> Dictionary:
	var data = JSON.parse_string(FileAccess.get_file_as_string(LAYOUT))
	if not data is Dictionary or not data.get("boxes") is Array:
		push_error("Shared arena layout missing or invalid: " + LAYOUT)
		return {}
	data["fingerprint"] = FileAccess.get_sha256(LAYOUT)
	return data

static func vector(values: Array) -> Vector3:
	return Vector3(float(values[0]), float(values[1]), float(values[2]))

static func box_bounds(box: Dictionary) -> AABB:
	var size := vector(box["size"])
	return AABB(vector(box["center"]) - size * 0.5, size)

static func build(root: Node3D, layout: Dictionary) -> void:
	for box: Dictionary in layout["boxes"]:
		var is_obstacle: bool = box["obstacle"]
		var body := StaticBody3D.new()
		body.name = box["id"]
		body.position = vector(box["center"])
		body.collision_layer = 2 if is_obstacle else 1
		body.collision_mask = 1
		if is_obstacle:
			body.add_to_group("obstacles")
		root.add_child(body)

		var dimensions := vector(box["size"])
		var collision := CollisionShape3D.new()
		collision.name = "CollisionShape3D"
		var shape := BoxShape3D.new()
		shape.size = dimensions
		collision.shape = shape
		body.add_child(collision)
		if DisplayServer.get_name() == "headless":
			continue
		var display := MeshInstance3D.new()
		var mesh := BoxMesh.new()
		mesh.size = dimensions
		var material := StandardMaterial3D.new()
		material.albedo_color = Color(0.39, 0.46, 0.50) if is_obstacle else Color(0.13, 0.17, 0.19)
		mesh.material = material
		display.mesh = mesh
		body.add_child(display)

static func demo_routes(layout: Dictionary, count: int) -> Array[PackedVector3Array]:
	var result: Array[PackedVector3Array] = []
	var bounds := vector(layout["size"])
	var divisions := 2 if count <= 32 else (4 if count <= 112 else 6)
	var sector := Vector2(bounds.x, bounds.z) / divisions
	var obstacles: Array = layout["boxes"].map(box_bounds)
	# Separate nearby routes by sector or altitude, even if they start together.
	for y in range(3, int(bounds.y) - 1, 3):
		for row in range(divisions):
			for col in range(divisions):
				var corner := Vector2(col, row) * sector
				var route := _sector_loop(corner, corner + sector, y, obstacles)
				if route.is_empty():
					continue
				var phase := (col + row + floori(y / 3.0)) % 4
				var direction := 1 if phase % 2 == 0 else -1
				var ordered := PackedVector3Array()
				for i in range(4):
					ordered.append(route[posmod(phase + direction * i, 4)])
				result.append(ordered)
				if result.size() == count:
					return result
	return result

static func _sector_loop(start: Vector2, end: Vector2, y: float, obstacles: Array) -> PackedVector3Array:
	var low := Vector2i(ceili(start.x + 1), ceili(start.y + 1))
	var high := Vector2i(floori(end.x - 1), floori(end.y - 1))
	var margin := Vector3.ONE * 0.75
	var best_area := 0
	var route := PackedVector3Array()
	for left in range(low.x, high.x):
		for right in range(high.x, left, -1):
			for front in range(low.y, high.y):
				for back in range(high.y, front, -1):
					var area := (right - left) * (back - front)
					if area <= best_area:
						continue
					var origin := Vector3(left, y, front)
					var extent := Vector3(right - left, 0, back - front)
					var swept := AABB(origin - margin, extent + 2 * margin)
					if obstacles.any(func(box: AABB): return swept.intersects(box)):
						continue
					best_area = area
					route = PackedVector3Array([origin, Vector3(right, y, front),
						origin + extent, Vector3(left, y, back)])
	return route
