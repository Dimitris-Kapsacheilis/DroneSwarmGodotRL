extends Node3D

var simulation_physics_ticks := 0

const DomainRandomization = preload("res://scripts/domain_randomization.gd")
var domain_model = DomainRandomization.new()
var domain_seed := 1

const JointCoordinator = preload("res://scripts/adjacent_joint_coordinator.gd")
var adjacent_safety := "legacy"
var joint_coordinator = JointCoordinator.new()

const AirSimBridge = preload("res://scripts/airsim/swarm_bridge.gd")
const SharedArena = preload("res://scripts/airsim/shared_arena.gd")

@export_group("Trajectory MPC")
@export_range(1, 50, 1) var mpc_prediction_horizon := 20
@export_range(1, 50, 1) var mpc_execution_steps := 3
@export_enum("trajectory", "local_step", "discrete", "bounded_routes", "adjacent26") var rl_action_mode := "trajectory"

@export_group("AirSim Mirror")
@export var use_airsim_bridge := false
@export var airsim_url := AirSimBridge.DEFAULT_URL
@export var airsim_show_free_voxels := true
var airsim_bridge: Node3D
var _airsim_status: Label
var _shared_arena: Dictionary = {}
var random_forest_view := false

func is_random_forest_view() -> bool:
	return random_forest_view

func _enter_tree() -> void:
	for argument in OS.get_cmdline_user_args():
		if argument == "--random-forest":
			random_forest_view = true
			$Obstacles.training_map = "forest"
			$Obstacles.moving_wildlife = true
			$NoFlyZoneManager.num_zones = 0
			$"Swarm Controller".num_drones = 3
		if argument == "--moving-obstacles":
			$Obstacles.moving_wildlife = true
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
	process_physics_priority = -100
	if DisplayServer.get_name() == "headless":
		for mesh_node in find_children("*", "MeshInstance3D", true, false):
			mesh_node.mesh = null
	$"Swarm Controller".reset_environment()
	if random_forest_view:
		var viewer := preload("res://scripts/maps/random_forest_view.gd").new()
		viewer.name = "RandomForestView"
		add_child(viewer)
	if DisplayServer.get_name() != "headless":
		var wind_visuals := preload("res://scripts/wind_visualizer.gd").new()
		wind_visuals.name = "WindVisuals"
		add_child(wind_visuals)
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
	airsim_bridge.context_source = _airsim_context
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

func _airsim_context() -> Dictionary:
	var swarm = $"Swarm Controller"
	var tick := Engine.get_physics_frames() - int(swarm.episode_start_frame)
	return {"episode": swarm.episode_id, "tick": tick,
		"simulation_seconds": tick * Engine.time_scale / Engine.physics_ticks_per_second,
		"layout_hash": swarm.layout_hash}

func _process(_delta: float) -> void:
	if airsim_bridge and _airsim_status:
		_airsim_status.text = airsim_bridge.status

func get_domain_model():
	return domain_model

func reset_domain(seed_value: int, episode: int, count: int) -> void:
	domain_model.reset(seed_value, episode, count)
	if is_instance_valid($Obstacles):
		$Obstacles.domain_map = domain_model.map_parameters() if domain_model.has_source("map") else {}

func set_training_seed(value: int) -> void:
	domain_seed = value
	$"Swarm Controller".rng.seed = value
	$GridManager.mission_seed = value ^ 104729
	$NoFlyZoneManager.rng.seed = value + 2
	$Obstacles.rng.seed = value + 1
	$Obstacles.reset_forest_sequence(value)

func configure_training_roster(options: Dictionary) -> void:
	if options.has("drone_count"):
		$"Swarm Controller".set_drone_count(clampi(str(options["drone_count"]).to_int(), 1, 6))

func configure_training(options: Dictionary) -> void:
	var grid := $GridManager as GridManager
	if options.has("moving_encounters"):
		$Obstacles.moving_encounters = str(options["moving_encounters"])
	if options.has("moving_obstacles"):
		$Obstacles.moving_wildlife = str(options["moving_obstacles"]).to_lower() == "true"
	var extent := str(options.get("forest_extent", "standard"))
	var sizes := {"compact": Vector3i(24, 24, 24), "standard": Vector3i(30, 30, 30), "wide": Vector3i(36, 24, 36)}
	if not sizes.has(extent) or (extent != "standard" and ($Obstacles.training_map != "forest" or not _shared_arena.is_empty())):
		push_error("Nonstandard forest extent requires the forest map without a shared arena")
		get_tree().quit(2)
		return
	if extent != "standard":
		grid.set_extent_before_training(sizes[extent])
		$Obstacles.spawn_box_size = Vector3(grid.grid_size) * grid.cell_size
		$Obstacles.spawn_center = $Obstacles.spawn_box_size * 0.5
	domain_model.enabled = str(options.get("domain_randomization", "false")).to_lower() == "true"
	if options.has("domain_sources"):
		domain_model.sources = Array(str(options["domain_sources"]).split(",", false))
	if options.has("domain_profile_file"):
		if not domain_model.load_empirical_profile(str(options["domain_profile_file"])):
			push_error("Cannot load domain profile")
			get_tree().quit(1)
	domain_model.map_family_override = str(options.get("domain_map_family", "auto"))
	domain_model.severity = clampf(str(options.get("domain_severity", "1")).to_float(), 0.0, 1.5)
	domain_model.physical_wind_mps = maxf(0.0, str(options["wind_mps"]).to_float()) if options.has("wind_mps") else -1.0
	domain_model.clean_fraction = clampf(str(options.get("domain_clean_fraction", "0.2")).to_float(), 0.0, 1.0)
	var mission: String = options.get("mission", grid.mission)
	if options.has("route_seed"):
		grid.mission_seed = str(options["route_seed"]).to_int()
	var shape: String = options.get("sensor_shape", grid.sensor_shape)
	if mission in ["coverage", "patrol", "following", "formation"]:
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
	grid.coordinated_frontiers = str(options.get("coordinated_frontiers", "false")).to_lower() == "true"
	grid.individual_discovery_fraction = clampf(str(options.get("individual_discovery_fraction", "0")).to_float(), 0.0, 1.0)
	if mission != "coverage" and (grid.coordinated_frontiers or grid.individual_discovery_fraction > 0.0):
		push_error("Frontier coordination and discovery credit require coverage")
		get_tree().quit(2)
		return
	adjacent_safety = options.get("adjacent_safety", "legacy")
	if adjacent_safety not in ["legacy", "shadow", "enforce", "estimated"]:
		push_error("Unknown adjacent_safety mode")
		get_tree().quit(2)
		return
	if adjacent_safety == "estimated" and (not domain_model.enabled or not domain_model.sources.has("localization")):
		push_error("Estimated safety requires domain randomization with localization enabled")
		get_tree().quit(2)
		return
	if adjacent_safety != "legacy" and (mode != "adjacent26" or mission != "coverage" or
		$"Swarm Controller".drones.size() != 3 or grid.cell_size != 1.0 or
		$Sync.action_repeat != 1 or not $Sync.macro_actions or
		grid.effective_sensor_shape() != "legacy" or grid.sensor_radius != 3):
		push_error("Adjacent safety requires three-drone unit-voxel coverage, adjacent26, macro actions, repeat 1 and legacy radius 3")
		get_tree().quit(2)
		return
	if str(options.get("battery_reserve_mode", "abort")) in ["return", "land"] and adjacent_safety not in ["enforce", "estimated"]:
		push_error("Recovery return requires enforced joint safety")
		get_tree().quit(2)
		return
	domain_model.onboard_arbitration = str(options.get("onboard_arbitration", "false")).to_lower() == "true"
	if domain_model.onboard_arbitration:
		joint_coordinator.onboard_arbitration = true
	joint_coordinator.trace_limit = clampi(str(options.get("joint_trace_limit", "0")).to_int(), 0, 100000)
	joint_coordinator.seed_value = str(options.get("env_seed", "1")).to_int()
	var decision_ticks := maxi(1, $Sync.action_repeat)
	for drone in $"Swarm Controller".drones:
		if options.has("drone_airspeed_mps"):
			var nav = drone.get_node("Navigator")
			nav.flight_speed = maxf(0.0, str(options["drone_airspeed_mps"]).to_float()) * nav.world_units_per_meter
		drone.battery_reserve_abort = clampf(str(options.get("battery_reserve_abort_threshold", "0")).to_float(), 0.0, 0.99)
		drone.battery_reserve_mode = str(options.get("battery_reserve_mode", "abort"))
		if drone.battery_reserve_mode not in ["abort", "return", "land"]:
			push_error("Unknown battery reserve mode")
			get_tree().quit(2)
			return
		if options.has("battery_seconds"):
			drone.max_battery = maxf(0.001, str(options["battery_seconds"]).to_float())
			drone.reset_battery()
		var controller: Node = drone.get_node("AIController3D")
		if options.has("coverage_reward_total"):
			controller.coverage_reward_total = maxf(0.0, str(options["coverage_reward_total"]).to_float())
		if options.has("obstacle_risk_weight"):
			controller.obstacle_risk_weight = maxf(0.0, str(options["obstacle_risk_weight"]).to_float())
		if options.has("collision_penalty"):
			var penalty := maxf(0.0, str(options["collision_penalty"]).to_float())
			for property in ["nfz_violation_penalty", "obstacle_collision_penalty", "teammate_collision_penalty"]:
				controller.set(property, penalty)
		if options.has("completion_bonus"):
			controller.completion_bonus = maxf(0.0, str(options["completion_bonus"]).to_float())
		for key in ["coverage_time_coefficient", "coverage_speed_bonus"]:
			if options.has(key):
				controller.set(key, maxf(0.0, str(options[key]).to_float()))
		# An explicit episode limit must also allow that many accepted moves.
		if options.has("max_episode_timesteps"):
			controller.max_episode_steps = maxi(controller.max_episode_steps, str(options["max_episode_timesteps"]).to_int())
		if options.has("max_accepted_actions_per_drone"):
			controller.max_episode_steps = maxi(1, str(options["max_accepted_actions_per_drone"]).to_int())
		if options.has("teammate_collision_penalty"):
			controller.teammate_collision_penalty = maxf(0.0, str(options["teammate_collision_penalty"]).to_float())
		controller.graph_observations = mode == "trajectory" and options.get("graph_observations", "false") == "true"
		controller.configure_actions(mode, predictions, replan_steps, decision_ticks)
		controller.observation_ages = str(options.get("observation_ages", "false")).to_lower() == "true"
		controller.adjacent_safety = adjacent_safety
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
	if options.has("nfz_count"):
		$NoFlyZoneManager.num_zones = clampi(str(options["nfz_count"]).to_int(), 0, 6)
	if options.has("forest_profile"):
		var profile := clampi(str(options["forest_profile"]).to_int(), 0, 99)
		var counts := [8, 20, 35, 55, 80]
		var heights := [Vector2(0.10, 0.22), Vector2(0.23, 0.38), Vector2(0.39, 0.55), Vector2(0.56, 0.74), Vector2(0.75, 0.98)]
		var widths := [Vector2(0.8, 1.4), Vector2(1.5, 2.4), Vector2(2.5, 3.8), Vector2(3.9, 5.5)]
		var density := floori(profile / 20.0)
		var height_index := floori((profile % 20) / 4.0)
		var width_index := profile % 4
		$Obstacles.training_map = "forest"
		$Obstacles.randomize_forest_each_episode = true
		$Obstacles.repeat_forest_layout = true
		$Obstacles.reset_forest_sequence(8000000 + profile)
		$Obstacles.forest_tree_count_min = counts[density]
		$Obstacles.forest_tree_count_max = counts[density]
		$Obstacles.forest_random_height_min = heights[height_index].x
		$Obstacles.forest_random_height_max = heights[height_index].y
		$Obstacles.forest_crown_width_min = widths[width_index].x
		$Obstacles.forest_crown_width_max = widths[width_index].y
		$NoFlyZoneManager.num_zones = 0
	joint_coordinator.reset_episode()
	$"Swarm Controller".reset_environment()

func prepare_training_transition() -> void:
	$GridManager.flush_patrol_time()


func coverage_timing_counts() -> Array:
	return [$GridManager.visited_cells.size(), $GridManager.total_traversable_cells]


func dispatch_adjacent_actions(agents: Array, actions: Array) -> bool:
	if adjacent_safety == "legacy":
		return false
	joint_coordinator.dispatch(agents, actions, $"Swarm Controller", $GridManager, adjacent_safety)
	return true

func joint_metrics() -> Dictionary:
	if joint_coordinator.trace_limit > 0:
		joint_coordinator.finish_trace($"Swarm Controller")
	var result := {"joint_raw_conflicts": joint_coordinator.raw_conflicts,
		"joint_predicted_boxes": joint_coordinator.predicted_boxes,
		"joint_predicted_box_only": joint_coordinator.predicted_box_only,
		"joint_denied_same_cell": joint_coordinator.denied_same_cell,
		"joint_denied_center": joint_coordinator.denied_center,
		"joint_denied_box": joint_coordinator.denied_box,
		"joint_denied_box_only": joint_coordinator.denied_box_only,
		"joint_denied_infeasible": joint_coordinator.denied_infeasible,
		"joint_proposed_denials": joint_coordinator.denials,
		"joint_selected_moves": joint_coordinator.selected_moves,
		"joint_valid_requests": joint_coordinator.valid_requests,
		"joint_infeasible": joint_coordinator.infeasible,
		"joint_deadlocks": joint_coordinator.deadlocks,
		"joint_differences": joint_coordinator.differences,
		"joint_observed_bumper_callbacks": $"Swarm Controller".observed_bumper_callbacks,
		"joint_ignored_transient_bumpers": $"Swarm Controller".ignored_transient_bumpers,
		"joint_minimum_distance": joint_coordinator.minimum_distance if is_finite(joint_coordinator.minimum_distance) else null}
	if joint_coordinator.trace_limit > 0:
		result["joint_trace"] = JSON.stringify(joint_coordinator.events)
	return result

func _physics_process(_delta: float) -> void:
	simulation_physics_ticks += 1
	domain_model.advance($"Swarm Controller".drones, $GridManager)
	if adjacent_safety in ["enforce", "estimated"] and is_instance_valid($"Swarm Controller") and not $"Swarm Controller".swarm_failed:
		joint_coordinator.revalidate($"Swarm Controller", $GridManager)


func reset_joint_episode() -> void:
	simulation_physics_ticks = 0
	joint_coordinator.reset_episode()
