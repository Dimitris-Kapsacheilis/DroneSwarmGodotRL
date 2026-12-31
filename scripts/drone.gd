class_name Drone
extends RigidBody3D

@onready var ai_controller: Node = get_node_or_null("AIController3D")
@onready var bumper: Area3D = get_node_or_null("Bumper") # Reference to the Area3D bumper node
@export var enable_physical_teammate_collision: bool = true
@export var drone_color: Color = Color.WHITE
@export var drone_id: int = -1
@export var flight_speed: float = 18.0 # Scaled dynamically by the HUD slider
@export var follow_strength: float = 14.0
# Battery Configuration
@export var max_battery: float = 120.0 # Time in seconds until the battery depletes
var current_battery: float = 120.0
var domain_model = null
var _last_energy_speed := 0.0
var battery_reserve_abort := 0.0
var battery_reserve_mode := "abort"
var energy_used := 0.0
var minimum_charge := 1.0
var maximum_estimation_error := 0.0
var minimum_estimated_lower_bound := 1.0

# Illustrative bound for the simulated bias model, expressed as charge fraction.
const BATTERY_ESTIMATE_UNCERTAINTY := 0.04

func battery_diagnostics() -> Dictionary:
	var truth := get_battery_ratio()
	var estimate := float(domain_model.battery_estimate(drone_id, truth)) if domain_model != null else truth
	var uncertainty := maxf(BATTERY_ESTIMATE_UNCERTAINTY, domain_model.battery_bias_bound) if domain_model != null and domain_model.has_source("battery") else 0.0
	return {
		"true_charge": truth, "estimated_charge": estimate,
		"uncertainty": uncertainty, "estimated_lower_bound": maxf(0.0, estimate - uncertainty),
		"energy_used": energy_used, "minimum_charge": minimum_charge,
		"maximum_estimation_error": maximum_estimation_error,
		"minimum_estimated_lower_bound": minimum_estimated_lower_bound
	}

signal collided(collider: Node)
var last_collision_source := ""
var target_waypoint: Vector3 = Vector3.INF
var assigned_waypoint_index: int = -1
var formation_offset: Vector3 = Vector3.ZERO
var leader: Drone = null
var is_leader: bool = false
var in_swarm_mode: bool = true
var all_drones: Array[Drone] = []
var current_formation: String = "line"

var swarm_controller: Node = null

var collective := 0.0
var pitch := 0.0
var roll := 0.0
var yaw := 0.0

const FOLLOW_STRENGTH := 14.0
const SMOOTH := 6.0

@onready var zone_manager = get_node_or_null("/root/Swarm Test/NoFlyZoneManager")
@onready var grid_manager = get_node_or_null("/root/Swarm Test/GridManager")

var coverage := 0.0

var current_target_pos: Vector3 = Vector3.ZERO
var has_target: bool = false

func _ready() -> void:
	if ai_controller == null:
		ai_controller = get_node_or_null("AIController3D")
	
	if ai_controller != null and ai_controller.has_method("init"):
		ai_controller.init(self)
	
	if DisplayServer.get_name() != "headless":
		_apply_color()
		_add_visibility_marker()
	reset_battery()
	add_to_group("drones")
	
	# Place the drone body on Layer 1 (Drones)
	set_collision_layer_value(1, true)
	# Allow rigid physics to interact with Layer 1 (drones) and Layer 2 (obstacles)
	set_collision_mask_value(1, enable_physical_teammate_collision)
	set_collision_mask_value(2, true)

	# Configure Bumper Area3D for Drone-to-Drone and Drone-to-Obstacle detection
	if bumper != null:
		bumper.set_collision_layer_value(1, true)
		bumper.set_collision_mask_value(1, enable_physical_teammate_collision) # Detect other drones on Layer 1
		bumper.set_collision_mask_value(2, true) # Detect obstacles on Layer 2

		if not bumper.body_entered.is_connected(_on_bumper_body_entered):
			bumper.body_entered.connect(_on_bumper_body_entered)
		if not bumper.area_entered.is_connected(_on_bumper_area_entered):
			bumper.area_entered.connect(_on_bumper_area_entered)
	else:
		push_error("Drone %d: Bumper (Area3D) child node was not found!" % drone_id)

func _on_bumper_body_entered(body: Node) -> void:
	if body == self or is_ancestor_of(body):
		return
	if body is Drone and is_instance_valid(swarm_controller) and not swarm_controller.accepts_peer_bumper(self, body):
		return
	last_collision_source = "bumper-body"
	collided.emit(body)

func _on_bumper_area_entered(area: Area3D) -> void:
	if area == bumper or is_ancestor_of(area):
		return
	var other_drone = area.get_parent()
	if is_instance_valid(other_drone) and other_drone != self:
		if other_drone is Drone and is_instance_valid(swarm_controller) and not swarm_controller.accepts_peer_bumper(self, other_drone):
			return
		last_collision_source = "bumper-area"
		collided.emit(other_drone)

func game_over():
	if ai_controller != null:
		if "done" in ai_controller:
			ai_controller.done = true
		if "needs_reset" in ai_controller:
			ai_controller.needs_reset = true

func _process(_delta: float) -> void:
	is_in_no_fly_zone()
	
func is_in_no_fly_zone() -> bool:
	if zone_manager == null:
		return false
	for zone in zone_manager.zones:
		zone.update_drone_state(global_position)
		if zone.contains_position(global_position):
			return true
	return false	
	
func _apply_color() -> void:
	if DisplayServer.get_name() == "headless":
		return
	var meshes = find_children("*", "MeshInstance3D", true, true)
	if meshes.is_empty():
		push_error("Drone %d: No MeshInstance3D found in your drone.tscn!" % drone_id)
		return

	for mesh: MeshInstance3D in meshes:
		if mesh.mesh == null:
			continue
		var mat := StandardMaterial3D.new()
		mat.albedo_color = drone_color
		mat.emission_enabled = true
		mat.emission = drone_color * 0.8
		mat.emission_energy_multiplier = 1.5
		mat.roughness = 0.2
		mat.metallic = 0.1
		var outline := ShaderMaterial.new()
		outline.shader = preload("res://scripts/drone_outline.gdshader")
		outline.set_shader_parameter("marker_color", drone_color)
		outline.render_priority = 120
		mat.next_pass = outline
		mesh.material_override = mat

func _add_visibility_marker() -> void:
	# A fixed screen-size identifier stays legible in every swarm camera.
	var marker := Label3D.new()
	marker.name = "VisibilityMarker"
	marker.text = "◇ %d" % (drone_id + 1)
	marker.position = Vector3(0, 1.2, 0)
	marker.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	marker.no_depth_test = true
	marker.fixed_size = true
	marker.pixel_size = 0.003
	marker.font_size = 40
	marker.outline_size = 12
	marker.modulate = drone_color.lightened(0.35)
	marker.outline_modulate = Color.BLACK
	marker.render_priority = 125
	marker.outline_render_priority = 124
	add_child(marker)

func go_to_waypoint(delta: float) -> void:
	var to_target = target_waypoint - global_position
	var distance = to_target.length()
	if distance < 0.5:
		linear_velocity = linear_velocity.lerp(Vector3.ZERO, 15.0 * delta)
		if distance < 0.3:
			if assigned_waypoint_index != -1 and swarm_controller:
				swarm_controller.clear_waypoint_color(assigned_waypoint_index)
			target_waypoint = Vector3.INF
			assigned_waypoint_index = -1
		return

	var desired_vel = to_target.normalized() * flight_speed
	var steering = (desired_vel - linear_velocity) * 28.0
	apply_central_force(steering + Vector3.UP * 9.8 * mass)
	angular_damp = 4.0
	linear_damp = 0.25
	
func set_formation_target(offset: Vector3, new_leader: Drone, formation: String) -> void:
	formation_offset = offset
	leader = new_leader
	current_formation = formation
	target_waypoint = Vector3.INF
	assigned_waypoint_index = -1
	in_swarm_mode = true

func clear_targets() -> void:
	target_waypoint = Vector3.INF
	assigned_waypoint_index = -1
	leader = null

func reset_flight_state(pos: Vector3, rot: Vector3 = Vector3.ZERO) -> void:
	global_position = pos
	global_rotation = rot
	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO
	collective = 0.0
	pitch = 0.0
	roll = 0.0
	yaw = 0.0
	sleeping = false
	clear_targets()
	is_leader = false
	reset_battery()
	var navigator := get_node_or_null("Navigator")
	if navigator and navigator.has_method("reset_rl_stats"):
		navigator.reset_rl_stats()

func get_battery_ratio() -> float:
	if max_battery <= 0.0:
		return 0.0
	return clampf(current_battery / max_battery, 0.0, 1.0)

func reset_battery() -> void:
	_last_energy_speed = 0.0
	current_battery = max_battery * (domain_model.initial_charge(drone_id) if domain_model != null else 1.0)
	energy_used = 0.0
	minimum_charge = get_battery_ratio()
	maximum_estimation_error = 0.0
	minimum_estimated_lower_bound = float(battery_diagnostics().estimated_lower_bound)
	_update_battery_diagnostics()

func _update_battery_diagnostics() -> void:
	var d := battery_diagnostics()
	minimum_charge = minf(minimum_charge, d.true_charge)
	maximum_estimation_error = maxf(maximum_estimation_error, absf(float(d.estimated_charge) - float(d.true_charge)))
	minimum_estimated_lower_bound = minf(minimum_estimated_lower_bound, d.estimated_lower_bound)

func get_rl_observation() -> Dictionary:
	return {
		"id": drone_id,
		"position": _vector3_to_array(global_position),
		"rotation": _vector3_to_array(global_rotation),
		"linear_velocity": _vector3_to_array(linear_velocity),
		"angular_velocity": _vector3_to_array(angular_velocity),
		"is_leader": is_leader,
		"has_waypoint": target_waypoint != Vector3.INF,
		"waypoint": [] if target_waypoint == Vector3.INF else _vector3_to_array(target_waypoint),
		"battery_ratio": get_battery_ratio()
	}

func set_boids_data(drones_list: Array[Drone]) -> void:
	all_drones = drones_list

func _physics_process(delta: float) -> void:
	var drain := 1.0
	var navigator = get_node_or_null("Navigator")
	if navigator != null and navigator.get("landed") == true:
		return
	if domain_model != null:
		var nav = get_node_or_null("Navigator")
		var moving: bool = nav != null and nav.has_target
		var climbing: bool = moving and nav.current_target_pos.y > global_position.y + 0.001
		var direction: Vector3 = (nav.current_target_pos - global_position).normalized() if moving else Vector3.ZERO
		var speed: float = nav.velocity.length() if nav != null else 0.0
		var nominal_speed: float = maxf(nav.flight_speed, 0.001) if nav != null else 1.0
		var acceleration_fraction := clampf((speed - _last_energy_speed) / nominal_speed, 0.0, 1.0)
		_last_energy_speed = speed
		drain = domain_model.energy_scale(drone_id, moving, climbing, global_position, direction, acceleration_fraction)
	var previous_battery := current_battery
	current_battery = maxf(current_battery - delta * drain, 0.0)
	energy_used += previous_battery - current_battery
	_update_battery_diagnostics()

	if ai_controller != null and "needs_reset" in ai_controller:
		if ai_controller.needs_reset:
			reset_flight_state(global_position, Vector3.ZERO)
			if ai_controller.has_method("reset"):
				ai_controller.reset()
			ai_controller.needs_reset = false
			return
	
	if target_waypoint != Vector3.INF:
		_go_to_waypoint(delta)
	elif leader != null and in_swarm_mode:
		if current_formation == "boids":
			_boids_behavior(delta)
		else:
			_follow_leader_formation(delta)
	elif is_leader:
		_keyboard_control(delta)
	else:
		linear_damp = 0.8
		angular_damp = 3.0

func _go_to_waypoint(delta: float) -> void:
	var to_target = target_waypoint - global_position
	var distance = to_target.length()
	if distance < 0.5:
		linear_velocity = linear_velocity.lerp(Vector3.ZERO, 15.0 * delta)
		if distance < 0.3:
			if assigned_waypoint_index != -1 and swarm_controller:
				swarm_controller.clear_waypoint_color(assigned_waypoint_index)
			target_waypoint = Vector3.INF
			assigned_waypoint_index = -1
		return

	var desired_vel = to_target.normalized() * 18.0
	var steering = (desired_vel - linear_velocity) * 28.0
	apply_central_force(steering + Vector3.UP * 9.8 * mass)
	angular_damp = 4.0
	linear_damp = 0.25

func _follow_leader_formation(delta: float) -> void:
	var desired_pos = leader.global_position + leader.global_transform.basis * formation_offset
	var to_target = desired_pos - global_position
	var distance = to_target.length()
	var follow_force = to_target.normalized() * FOLLOW_STRENGTH * min(distance, 20.0)
	var velocity_match = (leader.linear_velocity - linear_velocity) * 5.0
	apply_central_force(follow_force + velocity_match + Vector3.UP * 9.8 * mass * 0.97)
	angular_damp = 3.0
	linear_damp = 0.3

func _boids_behavior(delta: float) -> void:
	var cohesion = Vector3.ZERO
	var separation = Vector3.ZERO
	var velocity_match = Vector3.ZERO
	var count = 0
	for other in all_drones:
		if other == self: continue
		var to_other = other.global_position - global_position
		var dist = to_other.length()
		if dist < 0.01: continue
		cohesion += other.global_position
		count += 1
		if dist < 4.0:
			separation -= to_other.normalized() * (5.0 / dist)
		velocity_match += other.linear_velocity
	if count > 0:
		cohesion = (cohesion / count) - global_position
		velocity_match /= count
	var boids_force = cohesion.normalized() * 11.0 + separation * 18.0 + velocity_match * 4.0
	apply_central_force(boids_force + Vector3.UP * 9.8 * mass * 0.97)
	angular_damp = 4.0
	linear_damp = 0.4

func _keyboard_control(delta: float) -> void:
	var input_thrust = Vector3.ZERO
	var input_yaw = 0.0
	if Input.is_action_pressed("thrust_up"):   input_thrust.y += 1.0
	if Input.is_action_pressed("thrust_down"): input_thrust.y -= 1.0
	if Input.is_action_pressed("pitch_up"):    input_thrust.z += 1.0
	if Input.is_action_pressed("pitch_down"):  input_thrust.z -= 1.0
	if Input.is_action_pressed("roll_left"):   input_thrust.x += 1.0
	if Input.is_action_pressed("roll_right"):  input_thrust.x -= 1.0
	if Input.is_action_pressed("yaw_left"):    input_yaw += 1.0
	if Input.is_action_pressed("yaw_right"):   input_yaw -= 1.0

	collective = lerp(collective, input_thrust.y, SMOOTH * delta)
	pitch     = lerp(pitch,     input_thrust.z, SMOOTH * delta)
	roll      = lerp(roll,      input_thrust.x, SMOOTH * delta)
	yaw       = lerp(yaw,       input_yaw,      SMOOTH * delta)

	var up_force = Vector3.UP * 9.8 * mass + Vector3.UP * collective * 8.0
	var local_force = Vector3(roll * 5.0, 0.0, pitch * 5.0)
	var global_force = global_transform.basis * local_force
	apply_central_force(up_force + global_force)
	apply_torque(Vector3.UP * yaw * 1.5)
	angular_damp = 2.0
	linear_damp = 0.1

func _vector3_to_array(value: Vector3) -> Array[float]:
	return [value.x, value.y, value.z]

# =====================================================
# NORTH-EAST-DOWN (NED) CONVERSION HELPERS
# =====================================================

## Converts Godot coordinates (+X East, +Y Up, -Z North) to NED (+X North, +Y East, +Z Down).
static func godot_to_ned(godot_vec: Vector3) -> Vector3:
	return Vector3(
		-godot_vec.z, # North
		 godot_vec.x, # East
		-godot_vec.y  # Down
	)

## Converts NED coordinates (+X North, +Y East, +Z Down) to Godot coordinates (+X East, +Y Up, -Z North).
static func ned_to_godot(ned_vec: Vector3) -> Vector3:
	return Vector3(
		 ned_vec.y, # East (X)
		-ned_vec.z, # Up   (Y)
		-ned_vec.x  # Forward/North (-Z)
	)

## Returns the drone's position in NED frame relative to an optional world origin.
func get_ned_position(origin: Vector3 = Vector3.ZERO) -> Vector3:
	return godot_to_ned(global_position - origin)

## Returns the drone's linear velocity in NED frame.
func get_ned_velocity() -> Vector3:
	var vel = linear_velocity# if self is RigidBody3D else (vel if "velocity" in self else Vector3.ZERO)
	return godot_to_ned(vel)

## Sets the drone's position from NED frame relative to an optional world origin.
func set_position_from_ned(ned_pos: Vector3, origin: Vector3 = Vector3.ZERO) -> void:
	global_position = origin + ned_to_godot(ned_pos)

# Add to drone.gd

## Returns all obstacles currently perceived within a given sensor radius with full SLAM telemetry
func get_perceived_obstacles_slam(radius: float = 20.0) -> Array[Dictionary]:
	var results: Array[Dictionary] = []
	var obstacles = get_tree().get_nodes_in_group("obstacles")
	for obs in obstacles:
		if is_instance_valid(obs) and not obs.is_queued_for_deletion():
			var dist = global_position.distance_to(obs.global_position)
			if dist <= radius:
				var tag = obs.get_node_or_null("ObstacleTag") as ObstacleTag
				if tag != null:
					var payload = tag.get_slam_payload()
					payload["relative_distance"] = dist
					results.append(payload)
	return results
