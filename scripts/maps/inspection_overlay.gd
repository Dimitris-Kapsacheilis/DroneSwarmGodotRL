extends Node3D
## Live wireframes for the same shapes and voxel dictionaries used by the scene.

var grid: Node
var drone_group := "inspection_drones"
var static_shapes := MeshInstance3D.new()
var moving_shapes := MeshInstance3D.new()
var moving_voxels := MeshInstance3D.new()
var static_voxels := MeshInstance3D.new()
var lattice := MeshInstance3D.new()
var volume_grid := MeshInstance3D.new()
var show_colliders := true
var show_voxels := true
var show_static_voxels := false
var refresh := 0.0
var material := StandardMaterial3D.new()

func setup(grid_node: Node) -> void:
	grid = grid_node
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.vertex_color_use_as_albedo = true
	material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	material.no_depth_test = true
	for node in [static_shapes, moving_shapes, moving_voxels, static_voxels, lattice, volume_grid]:
		add_child(node)
		node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	static_voxels.visible = false
	volume_grid.visible = false
	_build_lattice()
	_build_static_shapes()
	_update_live()

func _process(delta: float) -> void:
	refresh += delta
	if refresh >= 0.12:
		refresh = 0.0
		_update_live()

func _begin() -> ImmediateMesh:
	var mesh := ImmediateMesh.new()
	mesh.surface_begin(Mesh.PRIMITIVE_LINES, material)
	return mesh

func _line(mesh: ImmediateMesh, a: Vector3, b: Vector3, color: Color) -> void:
	mesh.surface_set_color(color)
	mesh.surface_add_vertex(a)
	mesh.surface_set_color(color)
	mesh.surface_add_vertex(b)

func _box(mesh: ImmediateMesh, pose: Transform3D, size: Vector3, color: Color) -> void:
	var corners: Array[Vector3] = []
	for i in range(8):
		var sign := Vector3(1 if i & 1 else -1, 1 if i & 2 else -1, 1 if i & 4 else -1)
		corners.append(pose * (sign * size * 0.5))
	for i in range(8):
		for bit in [1, 2, 4]:
			if not (i & bit):
				_line(mesh, corners[i], corners[i | bit], color)

func _finish(node: MeshInstance3D, mesh: ImmediateMesh) -> void:
	mesh.surface_end()
	node.mesh = mesh

func _build_lattice() -> void:
	var mesh := _begin()
	var size: Vector3 = Vector3(grid.grid_size) * float(grid.cell_size)
	var cell: float = grid.cell_size
	for x in range(grid.grid_size.x + 1):
		_line(mesh, Vector3(x * cell, 0.025, 0), Vector3(x * cell, 0.025, size.z), Color(0.6, 0.8, 1, 0.55))
	for z in range(grid.grid_size.z + 1):
		_line(mesh, Vector3(0, 0.025, z * cell), Vector3(size.x, 0.025, z * cell), Color(0.6, 0.8, 1, 0.55))
	_finish(lattice, mesh)
	var volume := _begin()
	var faint := Color(0.6, 0.8, 1, 0.06)
	for x in range(grid.grid_size.x + 1):
		for z in range(grid.grid_size.z + 1):
			var p := Vector3(x * cell, 0, z * cell)
			_line(volume, p, p + Vector3.UP * size.y, faint)
	for y in range(1, grid.grid_size.y + 1):
		for x in range(grid.grid_size.x + 1):
			_line(volume, Vector3(x * cell, y * cell, 0), Vector3(x * cell, y * cell, size.z), faint)
		for z in range(grid.grid_size.z + 1):
			_line(volume, Vector3(0, y * cell, z * cell), Vector3(size.x, y * cell, z * cell), faint)
	_finish(volume_grid, volume)

func _shapes(mesh: ImmediateMesh, body: Node, color: Color) -> void:
	for child in body.get_children():
		var collider := child as CollisionShape3D
		if collider != null and not collider.disabled and collider.shape is BoxShape3D:
			_box(mesh, collider.global_transform, (collider.shape as BoxShape3D).size, color)

func _build_static_shapes() -> void:
	var mesh := _begin()
	for body in get_tree().get_nodes_in_group("obstacles"):
		if not body.has_method("distance_to_surface"):
			_shapes(mesh, body, Color(1.0, 0.65, 0.15, 0.9))
	_finish(static_shapes, mesh)

func _update_live() -> void:
	if not is_instance_valid(grid):
		return
	if show_colliders:
		var shapes := _begin()
		for body in get_tree().get_nodes_in_group("obstacles"):
			if body.has_method("distance_to_surface"):
				_shapes(shapes, body, Color(1.0, 0.25, 0.65, 1.0))
		for body in get_tree().get_nodes_in_group(drone_group):
			_shapes(shapes, body, Color(0.15, 1.0, 0.85, 1.0))
		_finish(moving_shapes, shapes)
	if show_voxels:
		var voxels := _begin()
		var cell: float = grid.cell_size
		for coord: Vector3i in grid.dynamic_obstacle_cells:
			_box(voxels, Transform3D(Basis.IDENTITY, grid.grid_to_world(coord)),
				Vector3.ONE * cell * 0.96, Color(1.0, 0.25, 0.3, 0.8))
		_finish(moving_voxels, voxels)

func toggle_colliders() -> void:
	show_colliders = not show_colliders
	static_shapes.visible = show_colliders
	moving_shapes.visible = show_colliders

func toggle_voxels() -> void:
	show_voxels = not show_voxels
	moving_voxels.visible = show_voxels

func toggle_static_voxels() -> void:
	show_static_voxels = not show_static_voxels
	static_voxels.visible = show_static_voxels
	if show_static_voxels:
		var mesh := _begin()
		for coord: Vector3i in grid.obstacle_cells:
			_box(mesh, Transform3D(Basis.IDENTITY, grid.grid_to_world(coord)),
				Vector3.ONE * float(grid.cell_size) * 0.97, Color(1, 0.7, 0.2, 0.45))
		_finish(static_voxels, mesh)
