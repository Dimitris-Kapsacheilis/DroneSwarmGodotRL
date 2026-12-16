extends Node3D

const AirSimBridge = preload("res://scripts/airsim/swarm_bridge.gd")
const SharedArena = preload("res://scripts/airsim/shared_arena.gd")

@export_group("Trajectory MPC")
@export_range(1, 50, 1) var mpc_prediction_horizon := 20
@export_range(1, 50, 1) var mpc_execution_steps := 3
@export_enum("trajectory", "local_step", "discrete", "bounded_routes") var rl_action_mode := "trajectory"

@export_group("AirSim Mirror")
@export var use_airsim_bridge := false
@export var airsim_url := AirSimBridge.DEFAULT_URL
@export var airsim_show_free_voxels := true
var airsim_bridge: Node3D
var _airsim_status: Label
var _shared_arena: Dictionary = {}

func _enter_tree() -> void:
	for argument in OS.get_cmdline_user_args():
		if argument == "--map=forest":
			$Obstacles.training_map = "forest"
			$NoFlyZoneManager.num_zones = 0
		elif argument == "--map=standard":
			$Obstacles.training_map = "standard"
	if $Obstacles.training_map == "forest":
		$NoFlyZoneManager.num_zones = 0
	if $Sync.interactive_training or not AirSimBridge.launch_options().get("shared_arena", false):
		return
	_shared_arena = SharedArena.read_layout()
	if not _shared_arena.is_empty():
		$GridManager.grid_size = Vector3i(SharedArena.vector(_shared_arena["size"]))
		$GridManager.cell_size = 1.0
		$Obstacles.shared_arena = _shared_arena
		$Obstacles.spawn_count = _shared_arena["boxes"].filter(func(box: Dictionary): return box["obstacle"]).size()
		$NoFlyZoneManager.num_zones = 0
		$Ground.hide()
		$Ground.collision_layer = 0
		$Ground.collision_mask = 0

func _ready() -> void:
	if DisplayServer.get_name() == "headless":
		for mesh_node in find_children("*", "MeshInstance3D", true, false):
			mesh_node.mesh = null
	$"Swarm Controller".reset_environment()
	if not $Sync.interactive_training:
		var options := AirSimBridge.launch_options()
		var launch_enabled: bool = get_tree().get_meta("launch_airsim_bridge", false)
		if launch_enabled:
			get_tree().remove_meta("launch_airsim_bridge")
		if options.get("enabled", use_airsim_bridge or launch_enabled):
			set_airsim_bridge(true)

func set_airsim_bridge(enabled: bool) -> void:
	if not enabled:
		if airsim_bridge:
			airsim_bridge.queue_free()
			airsim_bridge = null
		if _airsim_status:
			_airsim_status.hide()
		return
	if airsim_bridge:
		return
	airsim_bridge = AirSimBridge.new()
	airsim_bridge.process_mode = Node.PROCESS_MODE_ALWAYS
	airsim_bridge.endpoint = AirSimBridge.launch_options().get("url", airsim_url)
	airsim_bridge.roster_source = _airsim_roster
	airsim_bridge.free_visible = airsim_show_free_voxels
	airsim_bridge.arena_fingerprint = _shared_arena.get("fingerprint", "")
	add_child(airsim_bridge)
	if DisplayServer.get_name() != "headless":
		if not _airsim_status:
			_airsim_status = Label.new()
			_airsim_status.add_theme_constant_override("outline_size", 5)
			$CanvasLayer.add_child(_airsim_status)
			_airsim_status.set_anchors_and_offsets_preset(Control.PRESET_BOTTOM_LEFT)
			_airsim_status.offset_left = 12.0
			_airsim_status.offset_top = -32.0
		_airsim_status.show()

func _airsim_roster() -> Array:
	var rows: Array = []
	for drone in $"Swarm Controller".drones:
		var navigator: Node = drone.get_node("Navigator")
		var waypoint = navigator.current_path.back() if navigator.has_target and not navigator.current_path.is_empty() else null
		rows.append(AirSimBridge.make_vehicle(drone.name, drone.global_position, navigator.sensor_heading, waypoint))
	return rows

func _process(_delta: float) -> void:
	if airsim_bridge and _airsim_status:
		_airsim_status.text = airsim_bridge.status

func set_training_seed(value: int) -> void:
	$"Swarm Controller".rng.seed = value
	$Obstacles.rng.seed = value + 1
	$Obstacles.forest_seed = value

func configure_training(options: Dictionary) -> void:
	var grid := $GridManager as GridManager
	var mission: String = options.get("mission", grid.mission)
	var shape: String = options.get("sensor_shape", grid.sensor_shape)
	if mission in ["coverage", "patrol"]:
		grid.mission = mission
	if shape in ["auto", "legacy", "box", "cone"]:
		grid.sensor_shape = shape
	grid.cone_length_voxels = clampi(options.get("cone_length_voxels", str(grid.cone_length_voxels)).to_int(), 1, 50)
	grid.heat_decay_seconds = clampf(options.get("heat_decay_seconds", str(grid.heat_decay_seconds)).to_float(), 0.5, 600.0)
	grid.heat_distance_falloff = clampf(options.get("heat_distance_falloff", str(grid.heat_distance_falloff)).to_float(), 0.0, 4.0)
	grid.patrol_heat.revisit_seconds = clampf(options.get("patrol_revisit_seconds", str(grid.patrol_heat.revisit_seconds)).to_float(), 1.0, 600.0)
	var predictions := clampi(options.get("mpc_prediction_horizon", str(mpc_prediction_horizon)).to_int(), 1, 50)
	var replan_steps := clampi(options.get("mpc_execution_steps", str(mpc_execution_steps)).to_int(), 1, predictions)
	var mode: String = options.get("action_mode", rl_action_mode)
	var decision_ticks := maxi(1, $Sync.action_repeat)
	for drone in $"Swarm Controller".drones:
		var controller: Node = drone.get_node("AIController3D")
		controller.configure_actions(mode, predictions, replan_steps, decision_ticks)
		controller.penalize_nfz_entry_in_simulation = options.get("nfz_training", "block") == "penalize"
		controller.patrol_heat_reward_weight = options.get("patrol_heat_reward_weight", str(controller.patrol_heat_reward_weight)).to_float()
		controller.patrol_team_gain_reward_weight = options.get("patrol_team_gain_reward_weight", str(controller.patrol_team_gain_reward_weight)).to_float()
		controller.patrol_drone_gain_reward_weight = options.get("patrol_drone_gain_reward_weight", str(controller.patrol_drone_gain_reward_weight)).to_float()
		controller.patrol_revisit_reward_weight = options.get("patrol_revisit_reward_weight", str(controller.patrol_revisit_reward_weight)).to_float()
	var scenario: String = options.get("scenario", "")
	if scenario != "":
		$Obstacles.training_map = "forest" if scenario == "forest" else "standard"
	match scenario:
		"open":
			$NoFlyZoneManager.num_zones = 0
			$Obstacles.spawn_count = 0
		"cluttered":
			$NoFlyZoneManager.num_zones = 3
			$Obstacles.spawn_count = 6
		"forest":
			$NoFlyZoneManager.num_zones = 0
		"standard":
			$NoFlyZoneManager.num_zones = 2
			$Obstacles.spawn_count = 2
	$"Swarm Controller".reset_environment()

func prepare_training_transition() -> void:
	$GridManager.flush_patrol_time()
