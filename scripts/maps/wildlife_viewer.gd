extends Node3D
## Standalone wildlife inspection scene. Drag to orbit, wheel to zoom.

var camera := Camera3D.new()
var center := Vector3(15, 2, 15)
var yaw := 0.8
var pitch := 0.55
var distance := 32.0
var dragging := false
var panning := false
var inspection := false
var paused := false
var overlay
var inspection_drones: Array[Node3D] = []
var wildlife: Array[Node] = []

func _ready() -> void:
	var seed_value := 1
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--seed="):
			seed_value = arg.trim_prefix("--seed=").to_int()
		if arg == "--inspection":
			inspection = true
	var grid: Node
	if inspection:
		grid = preload("res://scripts/grid_manager.gd").new()
		grid.name = "GridManager"
		add_child(grid)
	var spawner = preload("res://scripts/ObstacleSpawner.gd").new()
	spawner.training_map = "forest"
	spawner.moving_wildlife = true
	spawner.reset_forest_sequence(seed_value)
	add_child(spawner)
	if inspection:
		for body in spawner.placed_obstacles:
			if body.has_method("distance_to_surface"):
				wildlife.append(body)
		var colors := [Color("#40dfdd"), Color("#ff7066"), Color("#b998ff")]
		for i in range(3):
			var drone = preload("res://scripts/maps/inspection_drone.gd").new()
			drone.setup(Vector3(9 + i * 6, 8 + i * 2, 12 + i * 3), i * 2.1, colors[i])
			drone.add_to_group("inspection_drones")
			add_child(drone)
			inspection_drones.append(drone)
		if DisplayServer.get_name() != "headless":
			overlay = preload("res://scripts/maps/inspection_overlay.gd").new()
			add_child(overlay)
			overlay.setup(grid)
	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-55, -35, 0)
	sun.light_energy = 1.2
	sun.shadow_enabled = true
	add_child(sun)
	var environment := WorldEnvironment.new()
	var sky := Environment.new()
	sky.background_mode = Environment.BG_COLOR
	sky.background_color = Color("#a8c9dd")
	sky.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	sky.ambient_light_color = Color("#dce8f5")
	sky.ambient_light_energy = 0.65
	environment.environment = sky
	add_child(environment)
	add_child(camera)
	camera.current = true
	var label := Label.new()
	label.text = "Wildlife viewer  |  Left drag to orbit  ·  Middle drag to pan  ·  Wheel to zoom"
	if inspection:
		label.text = "Inspection  |  G floor grid  ·  H 3D grid  ·  C colliders  ·  V moving voxels  ·  B tree voxels  ·  P pause\nAmber trees  ·  Pink wildlife  ·  Cyan drones  ·  Red moving voxels\nLeft drag orbit  ·  Middle drag pan  ·  Wheel zoom"
	label.position = Vector2(16, 16)
	label.add_theme_constant_override("outline_size", 4)
	var layer := CanvasLayer.new()
	add_child(layer)
	layer.add_child(label)
	_update_camera()

func _unhandled_input(event: InputEvent) -> void:
	if inspection and overlay != null and event is InputEventKey and event.pressed and not event.echo:
		match event.keycode:
			KEY_G:
				overlay.lattice.visible = not overlay.lattice.visible
			KEY_H:
				overlay.volume_grid.visible = not overlay.volume_grid.visible
			KEY_C:
				overlay.toggle_colliders()
			KEY_V:
				overlay.toggle_voxels()
			KEY_B:
				overlay.toggle_static_voxels()
			KEY_P:
				paused = not paused
				for body in wildlife + inspection_drones:
					body.set_physics_process(not paused)
	if event is InputEventMouseButton:
		if event.button_index == MOUSE_BUTTON_LEFT or event.button_index == MOUSE_BUTTON_RIGHT:
			dragging = event.pressed
		elif event.button_index == MOUSE_BUTTON_MIDDLE:
			panning = event.pressed
		elif event.pressed and event.button_index == MOUSE_BUTTON_WHEEL_UP:
			distance = maxf(2.0, distance * 0.85)
		elif event.pressed and event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			distance = minf(75.0, distance / 0.85)
	elif event is InputEventMouseMotion and dragging:
		yaw -= event.relative.x * 0.006
		pitch = clampf(pitch + event.relative.y * 0.006, -0.15, 1.45)
	elif event is InputEventMouseMotion and panning:
		center += (-camera.basis.x * event.relative.x + camera.basis.y * event.relative.y) * distance * 0.0015
	_update_camera()

func _update_camera() -> void:
	camera.position = center + Vector3(sin(yaw) * cos(pitch), sin(pitch), cos(yaw) * cos(pitch)) * distance
	camera.look_at(center)
