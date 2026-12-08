extends Node3D

@export_group("Trajectory MPC")
@export_range(1, 50, 1) var mpc_prediction_horizon := 20
@export_range(1, 50, 1) var mpc_execution_steps := 3
@export_enum("trajectory", "local_step", "discrete", "bounded_routes") var rl_action_mode := "trajectory"

func _ready() -> void:
	if DisplayServer.get_name() == "headless":
		for mesh_node in find_children("*", "MeshInstance3D", true, false):
			mesh_node.mesh = null
	$"Swarm Controller".reset_environment()

func set_training_seed(value: int) -> void:
	$"Swarm Controller".rng.seed = value
	$Obstacles.rng.seed = value + 1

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
	var scenario: String = options.get("scenario", "standard")
	match scenario:
		"open":
			$NoFlyZoneManager.num_zones = 0
			$Obstacles.spawn_count = 0
		"cluttered":
			$NoFlyZoneManager.num_zones = 3
			$Obstacles.spawn_count = 6
	$"Swarm Controller".reset_environment()

func prepare_training_transition() -> void:
	$GridManager.flush_patrol_time()
