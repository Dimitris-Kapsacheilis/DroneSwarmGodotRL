# camera_follow.gd
extends Camera3D

enum CameraMode {
	FOLLOW,   # Smoothly follows behind the leader / first drone
	MANUAL,   # Free-fly mode using WASD + mouse
	STATIC,   # Top-down orthographic view of the grid
	SIDE      # Side orthographic view of the grid
}

@export var current_mode: CameraMode = CameraMode.STATIC
@export var swarm_controller: Node3D
@export var follow_distance: float = 25.0
@export var height_offset: float = 12.0
@export var smoothness: float = 5.0

@onready var grid_manager = get_node_or_null("/root/Swarm Test/GridManager")

var yaw: float = 0.0
var pitch: float = 0.0
var is_active_for_input: bool = false
var _manual_initialized: bool = false

func _ready() -> void:
	var viewport := get_viewport()
	if not viewport.has_meta("drone_edge_indicators"):
		viewport.set_meta("drone_edge_indicators", true)
		var layer := CanvasLayer.new()
		layer.layer = 5
		viewport.add_child.call_deferred(layer)
		layer.add_child(preload("res://scripts/drone_edge_indicators.gd").new())
	far = 1000.0
	fov = 65.0
	_init_camera_mode()
	# Defer manual camera positioning so GridManager and Drones are fully loaded
	callable_init_manual.call_deferred()

var callable_init_manual = func():
	if current_mode == CameraMode.MANUAL:
		reset_manual_camera_view()

func _init_camera_mode() -> void:
	match current_mode:
		CameraMode.STATIC:
			projection = Camera3D.PROJECTION_ORTHOGONAL
		CameraMode.SIDE:
			projection = Camera3D.PROJECTION_ORTHOGONAL
		_:
			projection = Camera3D.PROJECTION_PERSPECTIVE

func _release_mouse() -> void:
	if is_active_for_input:
		is_active_for_input = false
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE

func _notification(what: int) -> void:
	if what == NOTIFICATION_WM_WINDOW_FOCUS_OUT or what == NOTIFICATION_EXIT_TREE:
		_release_mouse()

func _input(event: InputEvent) -> void:
	if current_mode != CameraMode.MANUAL or not is_current():
		_release_mouse()
		return
	if event is InputEventKey and event.pressed and not event.echo:
		if event.keycode == KEY_ESCAPE:
			_release_mouse()
		elif event.keycode == KEY_F:
			reset_manual_camera_view()
	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_RIGHT:
		if event.pressed:
			is_active_for_input = true
			Input.mouse_mode = Input.MOUSE_MODE_CAPTURED
		else:
			_release_mouse()
	if is_active_for_input and event is InputEventMouseMotion:
		yaw -= event.screen_relative.x * 0.005
		pitch = clampf(pitch - event.screen_relative.y * 0.005, -1.57, 1.57)
		rotation = Vector3(pitch, yaw, 0.0)

func _process(delta: float) -> void:
	match current_mode:
		CameraMode.MANUAL:
			if not _manual_initialized and is_instance_valid(grid_manager):
				reset_manual_camera_view()
			_manual_camera_movement(delta)
		CameraMode.FOLLOW:
			_follow_leader_camera(delta)
		CameraMode.STATIC:
			_static_camera_tracking(delta)
		CameraMode.SIDE:
			_side_camera_tracking(delta)

# =========================================================================
# MANUAL CAMERA CONTROLS & SPAWN POSITIONING
# =========================================================================

## Places the camera at an elevated 3D diagonal looking directly at the grid/swarm
func reset_manual_camera_view() -> void:
	projection = Camera3D.PROJECTION_PERSPECTIVE
	if not is_instance_valid(grid_manager):
		return

	# Frame the entire world volume, even when the leader starts near a corner.
	var extent := Vector3(grid_manager.grid_size) * float(grid_manager.cell_size)
	var target_center := extent * 0.5
	var outward := Vector3(-1.0, 1.15, -1.0).normalized()
	var view_basis := Basis.looking_at(-outward, Vector3.UP)
	var viewport_size := get_viewport().get_visible_rect().size
	var aspect := maxf(0.1, viewport_size.x / maxf(1.0, viewport_size.y))
	keep_aspect = Camera3D.KEEP_HEIGHT
	var vertical_tan := tan(deg_to_rad(fov * 0.5))
	var horizontal_tan := vertical_tan * aspect
	var distance := 0.0
	for x in [0.0, 1.0]:
		for y in [0.0, 1.0]:
			for z in [0.0, 1.0]:
				var corner := Vector3(extent.x * x, extent.y * y, extent.z * z)
				var local_corner := view_basis.inverse() * (corner - target_center)
				var depth_needed := maxf(absf(local_corner.x) / horizontal_tan, absf(local_corner.y) / vertical_tan)
				distance = maxf(distance, local_corner.z + depth_needed * 1.15)
	global_position = target_center + outward * distance
	look_at(target_center, Vector3.UP)

	# Synchronize rotation variables
	pitch = rotation.x
	yaw = rotation.y
	_manual_initialized = true

func _manual_camera_movement(delta: float) -> void:
	# Allow camera movement with a focused button, while leaving text entry alone.
	var focus := get_viewport().gui_get_focus_owner()
	if focus is LineEdit or focus is TextEdit:
		return
	var direction := Vector3.ZERO
	var view_axes := global_transform.basis.orthonormalized()
	if Input.is_physical_key_pressed(KEY_W):
		direction -= view_axes.z
	if Input.is_physical_key_pressed(KEY_S):
		direction += view_axes.z
	if Input.is_physical_key_pressed(KEY_A):
		direction -= view_axes.x
	if Input.is_physical_key_pressed(KEY_D):
		direction += view_axes.x
	if Input.is_physical_key_pressed(KEY_E):
		direction += Vector3.UP
	if Input.is_physical_key_pressed(KEY_Q):
		direction -= Vector3.UP
	var speed := 100.0 if Input.is_physical_key_pressed(KEY_SHIFT) else 40.0
	global_position += direction.normalized() * speed * delta

# =========================================================================
# FOLLOW & ORTHOGRAPHIC MODES
# =========================================================================

func _get_target_drone() -> Node3D:
	if is_instance_valid(swarm_controller):
		if "current_leader" in swarm_controller and is_instance_valid(swarm_controller.current_leader):
			return swarm_controller.current_leader
		if "drones" in swarm_controller and swarm_controller.drones.size() > 0:
			var d = swarm_controller.drones[0]
			if is_instance_valid(d):
				return d

	var drones_in_group = get_tree().get_nodes_in_group("drones")
	if drones_in_group.size() > 0 and is_instance_valid(drones_in_group[0]):
		return drones_in_group[0]

	return null

func _follow_leader_camera(delta: float) -> void:
	projection = Camera3D.PROJECTION_PERSPECTIVE
	var leader = _get_target_drone()
	if not is_instance_valid(leader):
		return

	var behind = -leader.global_transform.basis.z * follow_distance
	var desired_pos = leader.global_position + behind + Vector3.UP * height_offset
	global_position = global_position.lerp(desired_pos, smoothness * delta)
	look_at(leader.global_position + Vector3.UP * 2.0)

func _static_camera_tracking(_delta: float) -> void:
	if not is_instance_valid(grid_manager):
		return
		
	projection = Camera3D.PROJECTION_ORTHOGONAL
	
	var vp = get_viewport()
	var vp_size = vp.get_visible_rect().size if vp else Vector2(1920, 1080)
	var aspect: float = max(0.1, vp_size.x / max(1.0, vp_size.y))

	var grid_w: float = grid_manager.grid_size.x
	var grid_d: float = grid_manager.grid_size.z
	
	var needed_for_depth = grid_d
	var needed_for_width = grid_w / aspect
	size = max(needed_for_depth, needed_for_width) * 1.15

	var grid_center_x: float = grid_w / 2.0
	var grid_center_z: float = grid_d / 2.0
	var camera_height: float = max(grid_w, grid_d) * 2.0
	
	position = Vector3(grid_center_x, camera_height, grid_center_z)
	var target_position = Vector3(grid_center_x, 0.0, grid_center_z)
	look_at(target_position, Vector3.FORWARD)

func _side_camera_tracking(_delta: float) -> void:
	if not is_instance_valid(grid_manager):
		return
		
	projection = Camera3D.PROJECTION_ORTHOGONAL

	var vp = get_viewport()
	var vp_size = vp.get_visible_rect().size if vp else Vector2(1920, 1080)
	var aspect: float = max(0.1, vp_size.x / max(1.0, vp_size.y))

	var grid_h: float = grid_manager.grid_size.y
	var grid_d: float = grid_manager.grid_size.z
	var grid_w: float = grid_manager.grid_size.x

	var needed_for_height = grid_h
	var needed_for_depth = grid_d / aspect
	size = max(needed_for_height, needed_for_depth) * 1.15

	var grid_center_x: float = grid_w / 2.0
	var grid_center_y: float = grid_h / 2.0
	var grid_center_z: float = grid_d / 2.0

	var camera_distance: float = max(grid_w, grid_d) * 2.0
	position = Vector3(grid_center_x + camera_distance, grid_center_y, grid_center_z)

	var target_position = Vector3(grid_center_x, grid_center_y, grid_center_z)
	look_at(target_position, Vector3.UP)
