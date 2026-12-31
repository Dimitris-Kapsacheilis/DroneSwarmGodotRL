extends MultiMeshInstance3D

@export var sample_count := 180
@export var update_interval := 0.08
var world: Node
var elapsed := 0.0
var wind_mesh: CylinderMesh

func _ready() -> void:
	world = get_parent()
	wind_mesh = CylinderMesh.new()
	wind_mesh.top_radius = 0.025
	wind_mesh.bottom_radius = 0.025
	wind_mesh.height = 1.0
	var mm := MultiMesh.new()
	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.use_colors = true
	mm.mesh = wind_mesh
	mm.instance_count = sample_count
	multimesh = mm
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.55, 0.85, 1.0, 0.68)
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material_override = mat
	cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	_update_field()

func _process(delta: float) -> void:
	elapsed += delta
	if elapsed < update_interval:
		return
	elapsed = 0.0
	_update_field()

func _update_field() -> void:
	if not is_instance_valid(world) or world.get_domain_model() == null:
		hide()
		return
	var model = world.get_domain_model()
	if not model.has_source("wind"):
		hide()
		return
	show()
	var grid = world.get_node_or_null("GridManager")
	if grid == null:
		hide()
		return
	var size: Vector3i = grid.grid_size
	var tick: int = model.tick
	var phase := float(tick % 997)
	for i in range(sample_count):
		var x: float = fposmod(float(i) * 0.61803398875, 1.0) * float(size.x) * grid.cell_size
		var y: float = 0.7 + fposmod(float(i) * 0.41421356237, 1.0) * maxf(1.0, float(size.y - 1)) * grid.cell_size
		var z: float = fposmod(float(i) * 0.73205080757, 1.0) * float(size.z) * grid.cell_size
		var point := Vector3(x, y, z)
		var wind: Vector3 = model.wind_at(point, tick)
		if model.live_mode or model.physical_wind_mps >= 0.0:
			wind *= 1.0
		else:
			wind *= 15.0
		var direction := Vector3(wind.x, 0.0, wind.z)
		var speed := direction.length()
		if speed < 0.0001:
			direction = Vector3.RIGHT
			speed = 0.0
		else:
			direction /= speed
		# Map local speed in m/s to both streak thickness and length.
		var strength := clampf(speed / 15.0, 0.0, 1.0)
		var length := lerpf(0.025, 2.4, pow(strength, 0.8))
		var midpoint := point + direction * length * (0.25 + 0.15 * sin(phase * 0.07 + float(i)))
		var rotation := Basis(Quaternion(Vector3.UP, direction))
		var width := 0.08 + 1.92 * strength
		var scale := Vector3(width, length, width)
		# Scale in the streak's local frame so its direction stays aligned with wind.
		multimesh.set_instance_transform(i, Transform3D(rotation * Basis.from_scale(scale), midpoint))
		multimesh.set_instance_color(i, Color(1.0, 1.0, 1.0, strength * strength) if speed > 0.01 else Color(1, 1, 1, 0))
