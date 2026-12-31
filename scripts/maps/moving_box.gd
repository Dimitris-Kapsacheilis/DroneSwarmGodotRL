extends AnimatableBody3D
## A generic, fixed-orientation box following a seeded sinusoidal lane.

var center := Vector3.ZERO
var axis := Vector3.RIGHT
var amplitude := 3.0
var angular_speed := 1.0
var phase := 0.0
var elapsed := 0.0
var velocity := Vector3.ZERO
var voxel_grid: Node

func setup(lane_center: Vector3, lane_axis: Vector3, half_length: float, speed: float, initial_phase: float, dimensions: Vector3, use_sphere: bool = false) -> void:
	sync_to_physics = false
	center = lane_center
	axis = lane_axis.normalized()
	amplitude = half_length
	angular_speed = speed / amplitude
	phase = initial_phase
	position = center + axis * amplitude * sin(phase)
	velocity = axis * amplitude * angular_speed * cos(phase)
	collision_layer = 2
	collision_mask = 1
	process_physics_priority = -110
	add_to_group("obstacles")
	add_to_group("moving_obstacles")
	var collider := CollisionShape3D.new()
	collider.name = "CollisionShape3D"
	if use_sphere:
		var shape := SphereShape3D.new()
		shape.radius = dimensions[dimensions.max_axis_index()] * 0.5
		collider.shape = shape
	else:
		var shape := BoxShape3D.new()
		shape.size = dimensions
		collider.shape = shape
	add_child(collider)
	if DisplayServer.get_name() != "headless":
		var mesh := MeshInstance3D.new()
		if use_sphere:
			var sphere := SphereMesh.new()
			sphere.radius = dimensions[dimensions.max_axis_index()] * 0.5
			sphere.height = sphere.radius * 2.0
			mesh.mesh = sphere
		else:
			var box := BoxMesh.new()
			box.size = dimensions
			mesh.mesh = box
		var material := StandardMaterial3D.new()
		material.albedo_color = Color(0.9, 0.45, 0.12)
		mesh.material_override = material
		add_child(mesh)
	var tag := ObstacleTag.new()
	tag.name = "ObstacleTag"
	tag.bounding_radius = dimensions.length() * 0.5
	add_child(tag)

func _physics_process(delta: float) -> void:
	elapsed += delta
	var angle := phase + elapsed * angular_speed
	position = center + axis * amplitude * sin(angle)
	velocity = axis * amplitude * angular_speed * cos(angle)
	if is_instance_valid(voxel_grid):
		voxel_grid.update_dynamic_obstacle(self)

