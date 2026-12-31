extends Node3D
## Drives the normal swarm navigators locally. No Python or policy connection.

var world
var swarm
var grid
var overlay
var camera: Camera3D
var center := Vector3(15, 5, 15)
var yaw := 0.8
var pitch := 0.65
var distance := 34.0
var orbiting := false
var panning := false
var moving := true
var rng := RandomNumberGenerator.new()
var retry := 0.0
var reset_delay := 0.0
var status: Label

func _ready() -> void:
	world = get_parent()
	swarm = world.get_node("Swarm Controller")
	grid = world.get_node("GridManager")
	process_physics_priority = 80
	rng.seed = 7341
	if DisplayServer.get_name() == "headless":
		return
	camera = Camera3D.new()
	status = Label.new()
	world.get_node("CanvasLayer").visible = false
	var multi = world.get_node_or_null("MultiViewContainer")
	if multi:
		multi.visible = false
	add_child(camera)
	camera.far = 1000
	camera.current = true
	_update_camera()
	overlay = preload("res://scripts/maps/inspection_overlay.gd").new()
	overlay.drone_group = "drones"
	world.add_child.call_deferred(overlay)
	overlay.call_deferred("setup", grid)
	var layer := CanvasLayer.new()
	layer.layer = 20
	add_child(layer)
	status.position = Vector2(16, 16)
	status.add_theme_constant_override("outline_size", 5)
	layer.add_child(status)
	_update_status()

func _physics_process(delta: float) -> void:
	if get_tree().paused or not is_instance_valid(swarm):
		return
	var needs_reset: bool = swarm.swarm_failed
	for drone in swarm.drones:
		var ai = drone.get_node("AIController3D")
		needs_reset = needs_reset or ai.done or ai.needs_reset
	if needs_reset:
		reset_delay += delta
		if reset_delay >= 1.0:
			swarm.reset_environment()
			reset_delay = 0.0
			if is_instance_valid(overlay):
				overlay._build_static_shapes()
				if overlay.show_static_voxels:
					overlay.toggle_static_voxels()
					overlay.toggle_static_voxels()
		return
	reset_delay = 0.0
	if not moving:
		return
	retry -= delta
	if retry > 0.0:
		return
	retry = 0.12
	for drone in swarm.drones:
		var nav = drone.get_node("Navigator")
		nav.flight_speed = 4.0
		if nav.has_target:
			continue
		var cell: Vector3i = grid.world_to_grid(drone.global_position)
		# Try random short routes, using the normal grid and navigator checks.
		for attempt in range(24):
			var step := Vector3i(rng.randi_range(-1, 1), rng.randi_range(-1, 1), rng.randi_range(-1, 1))
			if step == Vector3i.ZERO:
				continue
			var target := cell + step * rng.randi_range(1, 3)
			if nav.start_direct_segment(target):
				break

func _unhandled_input(event: InputEvent) -> void:
	if DisplayServer.get_name() == "headless":
		return
	if event is InputEventKey and event.pressed and not event.echo:
		match event.keycode:
			KEY_R:
				moving = not moving
			KEY_P:
				get_tree().paused = not get_tree().paused
				# Keep this viewer responsive while paused.
				process_mode = Node.PROCESS_MODE_ALWAYS if get_tree().paused else Node.PROCESS_MODE_INHERIT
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
		_update_status()
	if event is InputEventMouseButton:
		if event.button_index == MOUSE_BUTTON_LEFT:
			orbiting = event.pressed
		elif event.button_index == MOUSE_BUTTON_MIDDLE:
			panning = event.pressed
		elif event.pressed and event.button_index == MOUSE_BUTTON_WHEEL_UP:
			distance = maxf(3.0, distance * 0.85)
		elif event.pressed and event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			distance = minf(80.0, distance / 0.85)
	elif event is InputEventMouseMotion and orbiting:
		yaw -= event.relative.x * 0.006
		pitch = clampf(pitch + event.relative.y * 0.006, -0.15, 1.45)
	elif event is InputEventMouseMotion and panning:
		center += (-camera.basis.x * event.relative.x + camera.basis.y * event.relative.y) * distance * 0.0015
	_update_camera()

func _update_camera() -> void:
	camera.position = center + Vector3(sin(yaw) * cos(pitch), sin(pitch), cos(yaw) * cos(pitch)) * distance
	camera.look_at(center)

func _update_status() -> void:
	status.text = "Forest random flight  |  R random drones: %s  ·  P pause all\nG floor  ·  H 3D grid  ·  C colliders  ·  V moving voxels  ·  B tree voxels\nAmber trees  ·  Pink wildlife  ·  Cyan drones  ·  Red moving voxels\nLeft drag orbit  ·  Middle drag pan  ·  Wheel zoom" % ("on" if moving else "off")
