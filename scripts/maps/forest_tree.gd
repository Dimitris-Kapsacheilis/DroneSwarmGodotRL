extends StaticBody3D

## Low-poly conifer. Box collision shapes also provide the grid footprint.
static func create(height: float, crown_width: float, variant: float) -> StaticBody3D:
	var tree := StaticBody3D.new()
	tree.collision_layer = 2
	tree.collision_mask = 1
	var trunk_height := height * 0.60
	var trunk_width := crown_width * 0.15
	var render := DisplayServer.get_name() != "headless"
	if render:
		var bark := StandardMaterial3D.new()
		bark.albedo_color = Color(0.28, 0.16, 0.08)
		var trunk := CylinderMesh.new()
		trunk.top_radius = trunk_width * 0.35
		trunk.bottom_radius = trunk_width * 0.55
		trunk.height = trunk_height
		trunk.radial_segments = 7
		var trunk_view := MeshInstance3D.new()
		trunk_view.mesh = trunk
		trunk_view.material_override = bark
		trunk_view.position.y = trunk_height * 0.5
		tree.add_child(trunk_view)
	_add_box(tree, Vector3(trunk_width, trunk_height, trunk_width), Vector3(0, trunk_height * 0.5, 0))
	var leaves := StandardMaterial3D.new()
	leaves.albedo_color = Color(0.10 + variant * 0.07, 0.29 + variant * 0.14, 0.12 + variant * 0.04)
	for level in range(3):
		var radius := crown_width * (0.5 - level * 0.09)
		var center := Vector3(0, height * (0.49 + level * 0.16), 0)
		if render:
			var cone := CylinderMesh.new()
			cone.top_radius = 0.0
			cone.bottom_radius = radius
			cone.height = height * 0.38
			cone.radial_segments = 8
			var view := MeshInstance3D.new()
			view.mesh = cone
			view.material_override = leaves
			view.position = center
			tree.add_child(view)
		_add_box(tree, Vector3(radius * 2.0, height * 0.38, radius * 2.0), center)
	return tree

static func _add_box(tree: StaticBody3D, size: Vector3, center: Vector3) -> void:
	var collider := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = size
	collider.shape = shape
	collider.position = center
	tree.add_child(collider)
