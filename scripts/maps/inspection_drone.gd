extends AnimatableBody3D
## Scripted inspection flight. Uses the training drone's body and bumper sizes.

var phase := 0.0
var elapsed := 0.0
var home := Vector3.ZERO
var tint := Color.WHITE

func setup(origin: Vector3, offset: float, color: Color) -> void:
	home = origin
	phase = offset
	tint = color
	position = _path()
	collision_layer = 1
	collision_mask = 2
	var collider := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(1.26172, 0.426697, 0.955933)
	collider.shape = box
	collider.position = Vector3(0, 0.082489, -0.0220337)
	add_child(collider)
	if DisplayServer.get_name() == "headless":
		return
	_view_box(Vector3.ZERO, Vector3(0.55, 0.20, 0.55), color)
	_view_box(Vector3.ZERO, Vector3(1.20, 0.08, 0.10), color.darkened(0.25))
	_view_box(Vector3.ZERO, Vector3(0.10, 0.08, 0.90), color.darkened(0.25))
	for x in [-0.52, 0.52]:
		for z in [-0.38, 0.38]:
			var rotor := MeshInstance3D.new()
			var disc := CylinderMesh.new()
			disc.top_radius = 0.15
			disc.bottom_radius = 0.15
			disc.height = 0.035
			disc.radial_segments = 12
			rotor.mesh = disc
			rotor.position = Vector3(x, 0.10, z)
			add_child(rotor)

func _view_box(center: Vector3, size: Vector3, color: Color) -> void:
	var view := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = size
	view.mesh = mesh
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	view.material_override = material
	view.position = center
	add_child(view)

func _path() -> Vector3:
	var a := phase + elapsed * 0.32
	return home + Vector3(cos(a) * 4.0, sin(a * 2.0) * 1.2, sin(a) * 4.0)

func _physics_process(delta: float) -> void:
	elapsed += delta
	var next := _path()
	var direction := next - position
	position = next
	if Vector2(direction.x, direction.z).length_squared() > 0.000001:
		rotation.y = atan2(-direction.x, -direction.z)
