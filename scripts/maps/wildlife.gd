extends AnimatableBody3D
## Procedural low-poly wildlife. Local forward is -Z.

var species := "bird"
var anchor := Vector3.ZERO
var phase := 0.0
var elapsed := 0.0
var velocity := Vector3.ZERO
var radius := 4.0
var lower := 0.8
var upper := 5.0
var wings: Array[Node3D] = []
var limits := Vector3(30, 30, 30)
var voxel_grid: Node
var _collision_boxes: Array = []

func setup(kind: String, start: Vector3, seed_phase: float, world_size: Vector3, climb_top: float = 5.0) -> void:
	sync_to_physics = false
	species = kind
	anchor = start
	phase = seed_phase
	limits = world_size
	upper = maxf(lower + 0.2, climb_top)
	position = _path(0.0)
	collision_layer = 2
	collision_mask = 1
	add_to_group("obstacles")
	add_to_group("moving_obstacles")
	process_physics_priority = -110
	_build_colliders()
	if DisplayServer.get_name() != "headless":
		_build_model()
	var tag := ObstacleTag.new()
	tag.name = "ObstacleTag"
	tag.category = ObstacleTag.ObstacleCategory.BIRD_WILDLIFE if kind == "bird" else ObstacleTag.ObstacleCategory.UNKNOWN
	# Enclose every compound collider even when the body rotates.
	var enclosing_radius := 0.0
	for box: AABB in _collision_boxes:
		for x in [box.position.x, box.end.x]:
			for y in [box.position.y, box.end.y]:
				for z in [box.position.z, box.end.z]:
					enclosing_radius = maxf(enclosing_radius, Vector3(x, y, z).length())
	tag.bounding_radius = enclosing_radius
	add_child(tag)

func set_voxel_grid(grid: Node) -> void:
	voxel_grid = grid
	if is_instance_valid(voxel_grid):
		voxel_grid.update_dynamic_obstacle(self)

## Distance to the union of the oriented body-part boxes at the current pose.
func distance_to_surface(point: Vector3) -> float:
	var local_point := to_local(point)
	var nearest := INF
	for box: AABB in _collision_boxes:
		var closest := local_point.clamp(box.position, box.end)
		nearest = minf(nearest, local_point.distance_squared_to(closest))
	return sqrt(nearest)

func segment_surface_distance(start: Vector3, end: Vector3) -> float:
	# In local coordinates, squared distance to a box is piecewise quadratic.
	# Evaluate each interval's minimum so thin intersections cannot fall between samples.
	var a := to_local(start)
	var b := to_local(end)
	var nearest := INF
	for box: AABB in _collision_boxes:
		nearest = minf(nearest, _segment_box_distance_squared(a, b, box))
	return sqrt(nearest)

func _segment_box_distance_squared(a: Vector3, b: Vector3, box: AABB) -> float:
	var direction := b - a
	var cuts: Array[float] = [0.0, 1.0]
	for axis in range(3):
		if absf(direction[axis]) < 0.0000001:
			continue
		for boundary: float in [box.position[axis], box.end[axis]]:
			var t := (boundary - a[axis]) / direction[axis]
			if t > 0.0 and t < 1.0:
				cuts.append(t)
	cuts.sort()
	var best := INF
	for i in range(cuts.size() - 1):
		var lo := cuts[i]
		var hi := cuts[i + 1]
		var midpoint := a + direction * ((lo + hi) * 0.5)
		var numerator := 0.0
		var denominator := 0.0
		for axis in range(3):
			var boundary := clampf(midpoint[axis], box.position[axis], box.end[axis])
			if boundary != midpoint[axis]:
				numerator += direction[axis] * (a[axis] - boundary)
				denominator += direction[axis] * direction[axis]
		var t := clampf(-numerator / denominator, lo, hi) if denominator > 0.0 else lo
		var point := a + direction * t
		best = minf(best, point.distance_squared_to(point.clamp(box.position, box.end)))
	return best

func _box(center: Vector3, size: Vector3) -> CollisionShape3D:
	var collider := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = size
	collider.shape = shape
	collider.position = center
	add_child(collider)
	# All training boxes are aligned with the animal's local axes.
	_collision_boxes.append(AABB(center - size * 0.5, size))
	return collider

func _build_colliders() -> void:
	# Fixed compound shapes keep physics and voxel updates independent of
	# render-only animation. These boxes deliberately approximate the silhouette.
	if species == "bird":
		_box(Vector3(0, 0.05, -0.02), Vector3(0.36, 0.40, 1.15))
		_box(Vector3(0, 0.05, 0.05), Vector3(1.70, 0.20, 0.34))
	elif species == "squirrel":
		_box(Vector3(0, 0.08, -0.10), Vector3(0.34, 0.55, 0.75))
		_box(Vector3(0, 0.22, 0.37), Vector3(0.28, 0.62, 0.30))
	else:
		_box(Vector3(0, 0, 0.02), Vector3(0.72, 0.77, 1.30))
		_box(Vector3(0, -0.56, 0.02), Vector3(0.60, 0.75, 1.12))
		_box(Vector3(0, 0.72, -0.70), Vector3(0.90, 1.15, 0.70))

func _path(t: float) -> Vector3:
	var a := phase + t * (0.55 if species == "bird" else 0.35)
	if species == "squirrel":
		return anchor + Vector3.UP * lerpf(lower, upper, (sin(a * 2.0) + 1.0) * 0.5)
	var r := 4.0 if species == "bird" else 3.0
	var p := anchor + Vector3(cos(a) * r, sin(a * 2.0) * 0.7 if species == "bird" else 0.0, sin(a) * r)
	p.x = clampf(p.x, 0.8, limits.x - 0.8)
	p.z = clampf(p.z, 0.8, limits.z - 0.8)
	p.y = clampf(p.y, 0.8, limits.y - 0.8)
	return p

func _physics_process(delta: float) -> void:
	if delta <= 0.0:
		return
	elapsed += delta
	var previous := position
	position = _path(elapsed)
	velocity = (position - previous) / delta
	if species != "squirrel" and Vector2(velocity.x, velocity.z).length_squared() > 0.001:
		rotation.y = atan2(-velocity.x, -velocity.z)
	elif species == "squirrel":
		rotation.x = PI * 0.5 if velocity.y >= 0.0 else -PI * 0.5
	if is_instance_valid(voxel_grid):
		voxel_grid.update_dynamic_obstacle(self)

func _process(_delta: float) -> void:
	# Wing flapping is purely visual and never changes the collision boxes.
	for i in range(wings.size()):
		wings[i].rotation.z = (1.0 if i == 0 else -1.0) * sin(elapsed * 12.0 + phase) * 0.65

func _piece(parent: Node3D, center: Vector3, size: Vector3, color: Color) -> MeshInstance3D:
	# Flat normals per triangle give the faceted silhouette its low-poly shading.
	var surface := SurfaceTool.new()
	surface.begin(Mesh.PRIMITIVE_TRIANGLES)
	var rings := 4
	var sides := 7
	for row in range(rings):
		for col in range(sides):
			var corners: Array[Vector3] = []
			for uv in [Vector2(0,0), Vector2(1,0), Vector2(1,1), Vector2(0,1)]:
				var lat: float = -PI * 0.5 + PI * (row + uv.y) / rings
				var lon: float = TAU * (col + uv.x) / sides
				corners.append(Vector3(cos(lat) * cos(lon), sin(lat), cos(lat) * sin(lon)) * size * 0.5)
			for index in [0, 1, 2, 0, 2, 3]:
				surface.add_vertex(corners[index])
	surface.generate_normals()
	var view := MeshInstance3D.new()
	view.mesh = surface.commit()
	var mat := StandardMaterial3D.new()
	mat.albedo_color = color
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	view.material_override = mat
	view.position = center
	parent.add_child(view)
	return view

func _rod(parent: Node3D, a: Vector3, b: Vector3, width: float, color: Color) -> void:
	var rod := MeshInstance3D.new()
	var mesh := CylinderMesh.new()
	mesh.top_radius = width * 0.5
	mesh.bottom_radius = width
	mesh.height = a.distance_to(b)
	mesh.radial_segments = 5
	mesh.rings = 0
	rod.mesh = mesh
	var mat := StandardMaterial3D.new()
	mat.albedo_color = color
	rod.material_override = mat
	parent.add_child(rod)
	rod.position = (a + b) * 0.5
	rod.quaternion = Quaternion(Vector3.UP, (b - a).normalized())

func _build_model() -> void:
	var brown := Color("#986137")
	var cream := Color("#e8c89a")
	if species == "bird":
		var blue := Color("#467c9c")
		_piece(self, Vector3.ZERO, Vector3(0.36, 0.34, 0.72), blue)
		_piece(self, Vector3(0,0.12,-0.30), Vector3(0.30,0.30,0.32), blue)
		_rod(self, Vector3(0,0.1,-0.4), Vector3(0,0.08,-0.59), 0.09, Color("#e4a344"))
		_piece(self, Vector3(0,0,0.40), Vector3(0.23,0.09,0.40), blue)
		for side in [-1, 1]:
			var pivot := Node3D.new()
			pivot.position = Vector3(side * 0.12, 0.05, 0)
			add_child(pivot)
			_piece(pivot, Vector3(side * 0.34,0,0.05), Vector3(0.78,0.10,0.34), blue.darkened(0.2))
			wings.append(pivot)
	elif species == "squirrel":
		var rust := Color("#b65d2c")
		_piece(self, Vector3.ZERO, Vector3(0.34,0.37,0.52), rust)
		_piece(self, Vector3(0,0.14,-0.24), Vector3(0.29,0.29,0.29), rust)
		for side in [-1, 1]:
			_piece(self, Vector3(side * 0.09,0.29,-0.22), Vector3(0.10,0.17,0.10), rust)
		_piece(self, Vector3(0,0.05,0.30), Vector3(0.20,0.22,0.35), rust)
		_piece(self, Vector3(0,0.26,0.38), Vector3(0.28,0.54,0.26), rust)
	else:
		_piece(self, Vector3(0,0,0), Vector3(0.72,0.77,1.30), brown)
		_rod(self, Vector3(0,0.12,-0.42), Vector3(0,0.65,-0.65), 0.18, brown)
		_piece(self, Vector3(0,0.66,-0.75), Vector3(0.40,0.43,0.62), brown)
		for x in [-0.23, 0.23]:
			for z in [-0.40, 0.43]:
				_rod(self, Vector3(x,-0.16,z), Vector3(x,-0.87,z + 0.05), 0.075, brown)
				_piece(self, Vector3(x,-0.86,z + 0.04), Vector3(0.14,0.14,0.22), Color("#493323"))
			_rod(self, Vector3(x * 0.5,0.82,-0.70), Vector3(x * 1.6,1.22,-0.57), 0.045, cream)
			_rod(self, Vector3(x * 1.3,1.10,-0.60), Vector3(x * 2,1.24,-0.79), 0.025, cream)
			_piece(self, Vector3(x * 0.9,0.79,-0.61), Vector3(0.16,0.13,0.28), brown)
