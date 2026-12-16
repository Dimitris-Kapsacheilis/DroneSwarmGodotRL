extends "res://scenes/swarm_test.gd"

const STEPS: Array[Vector3i] = [Vector3i.RIGHT, Vector3i.LEFT, Vector3i.UP, Vector3i.DOWN, Vector3i.FORWARD, Vector3i.BACK]
const MapReceiver = preload("res://scripts/OctoMapReceiver.gd")

@onready var grid: GridManager = $GridManager
@onready var swarm: Node = $"Swarm Controller"
@onready var sync_node: Node = $Sync
@onready var camera: Camera3D = $InspectionCamera
@onready var hud: CanvasLayer = $SandboxHUD

var selected_drone := 0
var movement := 0
var camera_mode := 0
var zoom := 1.0
var flight_speed := 10.0
var layout_seed := 1
var rng := RandomNumberGenerator.new()
var map_receiver: Node3D


func _ready() -> void:
	super._ready()
	for viewport in $MultiViewContainer.find_children("*", "SubViewport"):
		viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	rebuild_layout()
	camera.make_current()
	_update_camera()


func get_selected_drone() -> Node3D:
	return swarm.drones[clampi(selected_drone, 0, swarm.drones.size() - 1)] if not swarm.drones.is_empty() else null


func rebuild_layout() -> void:
	if sync_node.connected or map_receiver != null:
		return
	seed(layout_seed)
	set_training_seed(layout_seed)
	rng.seed = layout_seed
	swarm.set_drone_count(swarm.num_drones)
	for drone in swarm.drones:
		drone.get_node("AIController3D").reset()
	apply_controller_settings()


func apply_controller_settings() -> void:
	for drone in swarm.drones:
		drone.get_node("Navigator").flight_speed = flight_speed
		var controller: Node = drone.get_node("AIController3D")
		controller.control_mode = controller.ControlModes.HUMAN
		controller.configure_actions(rl_action_mode, mpc_prediction_horizon, mpc_execution_steps, sync_node.action_repeat)


func cancel_flight() -> void:
	for drone in swarm.drones:
		drone.get_node("Navigator").cancel_current_target()


func set_heading(yaw: float) -> void:
	var drone := get_selected_drone()
	if drone:
		drone.get_node("Navigator").set_sensor_heading(Vector3.FORWARD.rotated(Vector3.UP, deg_to_rad(yaw)))


func connect_trainer(port: int) -> bool:
	if map_receiver != null:
		return false
	movement = 0
	rebuild_layout()
	grid.sensor_sampling_enabled = true
	grid.sensor_drone_filter = -1
	sync_node.args["scenario"] = "sandbox"
	sync_node.args["env_seed"] = str(layout_seed)
	return sync_node.connect_interactive_training(port)


func open_airsim_view(port: int, viewport: SubViewport) -> bool:
	if sync_node.connected or map_receiver != null:
		return false
	cancel_flight()
	var map_camera := Camera3D.new()
	viewport.add_child(map_camera)
	map_camera.make_current()
	map_receiver = MapReceiver.new()
	map_receiver.listen_port = port
	map_receiver.overview_camera = map_camera
	viewport.add_child(map_receiver)
	if not map_receiver.udp.is_bound():
		close_airsim_view(viewport)
		return false
	get_tree().paused = true
	return true


func close_airsim_view(viewport: SubViewport) -> void:
	if is_instance_valid(map_receiver):
		map_receiver.udp.close()
		map_receiver = null
	for child in viewport.get_children():
		viewport.remove_child(child)
		child.queue_free()
	get_tree().paused = false


func _process(_delta: float) -> void:
	_update_camera()


func _update_camera() -> void:
	var drone := get_selected_drone()
	if not is_instance_valid(drone):
		return
	var center := drone.global_position
	var offset := Vector3(10, 7, 6)
	match camera_mode:
		0:
			center += drone.get_node("Navigator").sensor_heading * minf(grid.cone_length_voxels * grid.cell_size * 0.4, 6.0)
		1:
			offset = Vector3(0, 17, 0.01)
		2:
			offset = Vector3(15, 1, 0)
		3:
			center = Vector3(grid.grid_size) * grid.cell_size * 0.5
			offset = Vector3(38, 32, 38)
	camera.position = center + offset * zoom
	camera.h_offset = -0.13 * offset.length() * zoom
	camera.look_at(center, Vector3.UP)


func _physics_process(_delta: float) -> void:
	if sync_node.connected or map_receiver != null:
		return
	for drone in swarm.drones:
		drone.reset_battery()
	if swarm.swarm_failed:
		cancel_flight()
		return
	if movement == 1:
		_keyboard_move()
	elif movement == 2:
		for drone in swarm.drones:
			var nav: Node = drone.get_node("Navigator")
			if not nav.has_target:
				_move(drone, STEPS[rng.randi_range(0, STEPS.size() - 1)] * rng.randi_range(2, 4))


func _keyboard_move() -> void:
	var drone := get_selected_drone()
	if not is_instance_valid(drone) or get_viewport().gui_get_focus_owner() is LineEdit:
		return
	var direction := Vector3i(
		_key(KEY_D) - _key(KEY_A), _altitude_input(), _key(KEY_S) - _key(KEY_W)
	)
	if direction != Vector3i.ZERO:
		_move(drone, direction)


func _key(code: Key) -> int:
	return int(Input.is_physical_key_pressed(code))

func _altitude_input() -> int:
	# Alternate keys allow climbing and descending while holding WASD.
	var climb := _key(KEY_E) or Input.is_key_pressed(KEY_SPACE)
	var descend := _key(KEY_Q) or Input.is_key_pressed(KEY_CTRL)
	return int(climb) - int(descend)


func _move(drone: Node3D, offset: Vector3i) -> void:
	var nav := drone.get_node("Navigator")
	if not nav.has_target:
		var target := grid.world_to_grid(drone.global_position) + offset
		if grid.is_cell_strictly_free(target):
			nav.start_direct_segment(target)
