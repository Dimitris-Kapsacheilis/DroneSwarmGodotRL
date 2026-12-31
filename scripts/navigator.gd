
extends Node3D

signal navigation_cancelled(blocked: bool)

# World units per second per unit of the exploratory wind field.
@export_range(0.001, 1000.0, 0.001, "or_greater") var world_units_per_meter: float = 1.0
@export_range(0.0, 100.0, 0.1, "or_greater") var stationkeeping_limit: float = 2.0
@export_range(0.0, 1000.0, 0.1, "or_greater") var wind_velocity_scale: float = 15.0
@export_range(0.0, 1000.0, 0.001, "or_greater") var flight_speed: float = 100.0
@export var rl_mode: bool = true

@export var grid_manager: GridManager

var domain_model = null
var motion_speed := 0.0
var motion_velocity := Vector3.ZERO
var rotor_acceleration := Vector3.ZERO
var rotor_orientation := Quaternion.IDENTITY
var rotor_angular_velocity := Vector3.ZERO
var rotor_motors := PackedFloat32Array()
var landed := false
var landing_approach := false
const ROTOR_RESPONSE_SECONDS := 0.06
const MAX_TILT_RADIANS := 0.65
const ATTITUDE_RATE := 6.0
# Bounded per-episode execution measurements in world units and seconds.
const WAYPOINT_TIMEOUT_SECONDS := 30.0
const TRACKING_SAMPLE_LIMIT := 4096
var waypoint_elapsed := 0.0
var waypoint_origin := Vector3.ZERO
var waypoint_initialized := false
var tracking_samples := PackedFloat32Array()
var tracking_sample_count := 0
var interrupted_steps := 0
var waypoint_timeouts := 0
var response_lag_seconds := 0.0
var stopping_distance := 0.0
var wind_displacement := 0.0
var recovery_seconds := 0.0
var recovery_active := false
var recovery_origin := Vector3.ZERO

func motion_diagnostics() -> Dictionary:
	var sorted := tracking_samples.duplicate()
	sorted.sort()
	var n := sorted.size()
	return {
		"tracking_samples": tracking_sample_count,
		"tracking_p95": sorted[clampi(ceili(n * 0.95) - 1, 0, n - 1)] if n > 0 else 0.0,
		"tracking_max": sorted[n - 1] if n > 0 else 0.0,
		"response_lag_seconds": response_lag_seconds,
		"stopping_distance": stopping_distance,
		"interrupted_steps": interrupted_steps,
		"waypoint_timeouts": waypoint_timeouts,
		"wind_displacement": wind_displacement,
		"recovery_seconds": recovery_seconds,
		"recovering": recovery_active
	}

func record_tracking(pos: Vector3, target: Vector3, delta: float) -> void:
	if not waypoint_initialized:
		waypoint_origin = pos
		waypoint_initialized = true
	var closest := Geometry3D.get_closest_point_to_segment(pos, waypoint_origin, target)
	var error := pos.distance_to(closest)
	tracking_sample_count += 1
	# Keep the latest bounded window for percentile reporting.
	if tracking_samples.size() >= TRACKING_SAMPLE_LIMIT:
		tracking_samples.remove_at(0)
	tracking_samples.append(error)

var safety_interventions := 0
var motion_wait := 0
var hold_anchor := Vector3.ZERO
var hold_anchor_valid := false
var drone: Node3D

var current_path: Array[Vector3] = []
var current_target_pos: Vector3 = Vector3.ZERO

# Keep the original edge for corner checks even after crossing a cell boundary.
var _edge_start: Vector3i
var _allow_nfz := false
var has_target: bool = false
var actions_taken: int = 0

var velocity: Vector3 = Vector3.ZERO
var last_position: Vector3 = Vector3.ZERO
var episode_distance := 0.0

var last_plan_rejected: bool = false
var sensor_heading := Vector3.FORWARD
var airframe: MeshInstance3D
var airframe_scale := Vector3.ONE


func _ready() -> void:
	drone = get_parent() as Node3D
	var ancestor := get_parent()
	while grid_manager == null and ancestor != null:
		grid_manager = ancestor.get_node_or_null("GridManager") as GridManager
		ancestor = ancestor.get_parent()

	if is_instance_valid(drone):
		hold_anchor = drone.global_position
		hold_anchor_valid = true
		last_position = drone.global_position
		if rl_mode and DisplayServer.get_name() != "headless":
			airframe = drone.get_node_or_null("MeshInstance3D") as MeshInstance3D
			if airframe:
				airframe_scale = airframe.global_basis.get_scale()
		if rl_mode and drone is RigidBody3D:
			drone.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
			drone.freeze = true

	if not is_instance_valid(grid_manager):
		push_error("Navigator: GridManager not found.")


func effective_speed() -> float:
	var base_speed := flight_speed * (0.15 if landing_approach else 1.0)
	if domain_model == null:
		return base_speed
	var id: int = drone.drone_id if is_instance_valid(drone) else 0
	return base_speed * domain_model.speed_scale(id)

func predict_path(start: Vector3, targets: Array, ticks: int, first_tick: int) -> Array:
	var dt := Engine.time_scale / Engine.physics_ticks_per_second
	if domain_model == null or not domain_model.active:
		return preload("res://scripts/adjacent_joint_geometry.gd").predict(start, targets, effective_speed() * dt, ticks)
	var points: Array = [start]
	var cursor := start
	var speed := motion_speed if has_target else 0.0
	var air_velocity := motion_velocity
	if estimated_policy() and domain_model != null:
		air_velocity = domain_model.estimated_velocity(drone.drone_id, motion_velocity)
	var forecast := wind_forecast(start)
	var rotor_state := rotor_snapshot()
	var wait: int = motion_wait if has_target else domain_model.response_ticks(drone.drone_id)
	var index := 0
	for step in range(ticks):
		if wait > 0:
			wait -= 1
			var held: Dictionary = hold_dynamics(cursor, hold_anchor if hold_anchor_valid else start, first_tick + step, dt, air_velocity, Vector3.ZERO, forecast, rotor_state)
			cursor = held.position
			air_velocity = held.air_velocity
			points.append(cursor)
			continue
		if index < targets.size():
			var result: Dictionary = domain_motion_step(cursor, targets[index], speed, first_tick + step, dt, air_velocity, Vector3.ZERO, forecast, rotor_state)
			cursor = result.position
			speed = result.speed
			air_velocity = result.air_velocity
			if cursor == targets[index]:
				index += 1
		else:
			var anchor: Vector3 = targets.back() if not targets.is_empty() else (hold_anchor if hold_anchor_valid and not has_target else start)
			var held: Dictionary = hold_dynamics(cursor, anchor, first_tick + step, dt, air_velocity, Vector3.ZERO, forecast, rotor_state)
			cursor = held.position
			air_velocity = held.air_velocity
		points.append(cursor)
	return points

# A bounded stationkeeping approximation. Wind moves the vehicle even when
# holding; proportional feedback pulls it back toward its commanded anchor.
func hold_step(pos: Vector3, anchor: Vector3, tick: int, delta: float) -> Vector3:
	if domain_model == null or not domain_model.has_source("wind"):
		return pos
	var wind: Vector3 = domain_model.wind_at(pos, tick)
	var candidate := pos + wind * wind_velocity_scale * delta
	candidate += ((anchor - pos) * 4.0).limit_length(stationkeeping_limit) * maxf(0.0, delta)
	return candidate if drift_is_safe(pos, candidate, false) else pos

func wind_forecast(start: Vector3) -> Vector3:
	if estimated_policy() and domain_model != null:
		# Current local wind measurement, held constant throughout the forecast.
		return domain_model.wind_at(start, prediction_tick())
	return Vector3.INF

func model_wind(pos: Vector3, tick: int, forecast: Vector3) -> Vector3:
	return domain_model.wind_at(pos, tick) if forecast == Vector3.INF else forecast

func hold_dynamics(pos: Vector3, anchor: Vector3, tick: int, delta: float, previous: Vector3, guard_offset: Vector3 = Vector3.ZERO, forecast: Vector3 = Vector3.INF, rotor_state: Dictionary = {}) -> Dictionary:
	if domain_model == null or not domain_model.has_source("motion"):
		if domain_model == null or not domain_model.has_source("wind"):
			return {"position": pos, "air_velocity": Vector3.ZERO, "intervention": false}
		var wind: Vector3 = model_wind(pos, tick, forecast)
		var candidate := pos + wind * wind_velocity_scale * delta
		candidate += ((anchor - pos) * 4.0).limit_length(stationkeeping_limit) * maxf(0.0, delta)
		var safe := drift_is_safe(pos, candidate, false, guard_offset)
		return {"position": candidate if safe else pos, "air_velocity": Vector3.ZERO, "intervention": not safe}
	var acceleration := float(domain_model.vehicles.get(drone.drone_id, {}).get("acceleration", 2500.0))
	var wind: Vector3 = model_wind(pos, tick, forecast) * wind_velocity_scale
	var desired := ((anchor - pos) * 4.0 - wind).limit_length(stationkeeping_limit)
	var next_velocity := rotor_velocity_step(previous, desired, acceleration, delta, rotor_state)
	var candidate := pos + (next_velocity + wind) * delta
	if not drift_is_safe(pos, candidate, false, guard_offset):
		return {"position": pos, "air_velocity": Vector3.ZERO, "intervention": true}
	return {"position": candidate, "air_velocity": next_velocity, "intervention": false}

func estimated_policy() -> bool:
	if not is_instance_valid(drone):
		return false
	var controller := drone.get_node_or_null("AIController3D")
	return controller != null and controller.get("adjacent_safety") == "estimated"

func execution_guard_offset() -> Vector3:
	if estimated_policy() and domain_model != null:
		return domain_model.estimated_position(drone.drone_id, drone.global_position) - drone.global_position
	return Vector3.ZERO

# The controller operates in the estimated frame. Apply its commanded
# displacement to the physical vehicle without snapping truth to the estimate.
var preview_drift_direction := Vector3.ZERO
var preview_wind_interval := -2147483648
var preview_slide_side := 0

func preview_drift_safe(before: Vector3, candidate: Vector3) -> bool:
	if not is_instance_valid(grid_manager):
		return true
	var a: Vector3i = grid_manager.world_to_grid(before)
	var b: Vector3i = grid_manager.world_to_grid(candidate)
	if not grid_manager.is_within_bounds(b):
		return false
	return a == b or grid_manager.is_straight_path_safe(a, b, false)

func physical_wind_preview() -> bool:
	return domain_model != null and (domain_model.live_mode or domain_model.physical_wind_mps >= 0.0) and domain_model.has_source("wind")

func preview_wind_velocity(pos: Vector3, tick: int) -> Vector3:
	return domain_model.wind_at(pos, tick) * world_units_per_meter

func strong_preview_drift(before: Vector3, tick: int, delta: float, command: Vector3 = Vector3.ZERO) -> Dictionary:
	var wind := preview_wind_velocity(before, tick) + command
	var interval := floori(float(tick) * Engine.time_scale / float(Engine.physics_ticks_per_second) / 4.0)
	if interval != preview_wind_interval or preview_drift_direction.is_zero_approx():
		preview_wind_interval = interval
		preview_slide_side = 0
		var settled_tick := tick + ceili(0.5 * Engine.physics_ticks_per_second / Engine.time_scale)
		preview_drift_direction = (preview_wind_velocity(before, settled_tick) + command).normalized()
	var distance := wind.length() * maxf(0.0, delta)
	var cell_size: float = float(grid_manager.cell_size) if is_instance_valid(grid_manager) else 1.0
	var steps := maxi(1, ceili(distance / maxf(0.01, cell_size * 0.35)))
	var stride := distance / float(steps)
	var cursor := before
	for step in range(steps):
		if stride <= 0.000001:
			break
		var forward := wind.normalized()
		if forward.is_zero_approx():
			break
		# Release the wall only when there is room beyond the next step.
		var lookahead := maxf(stride, cell_size * 1.5)
		if preview_drift_safe(cursor, cursor + forward * lookahead):
			preview_slide_side = 0
		var direction := forward
		if not preview_drift_safe(cursor, cursor + direction * stride) or preview_slide_side != 0:
			var found := false
			# Pick a side once, then follow that side around corners.
			for turn in range(1, 13):
				var angle := float(turn) * PI / 12.0
				var sides: Array = [1, -1] if preview_slide_side == 0 else [preview_slide_side]
				for side: int in sides:
					var trial := forward.rotated(Vector3.UP, angle * side)
					if preview_drift_safe(cursor, cursor + trial * stride):
						direction = trial
						preview_slide_side = side
						found = true
						break
				if found:
					break
			if not found:
				break
		cursor += direction * stride
		preview_drift_direction = direction
	return {"position": cursor, "air_velocity": Vector3.ZERO, "intervention": cursor.is_equal_approx(before) and distance > 0.0}

func execute_hold(before: Vector3, tick: int, delta: float) -> Dictionary:
	# Strong interactive wind represents an external displacement. Evaluate
	# physical grid clearance in world coordinates, independently of the
	# controller's potentially incomplete map.
	if physical_wind_preview():
		var wind := preview_wind_velocity(before, tick)
		var correction := ((hold_anchor - before) * 4.0 - wind).limit_length(minf(stationkeeping_limit, effective_speed()))
		var candidate := before + (wind + correction) * delta
		if preview_drift_safe(before, candidate):
			return {"position": candidate, "air_velocity": correction, "intervention": false}
		return strong_preview_drift(before, tick, delta, correction)
	var offset := execution_guard_offset()
	var forecast := model_wind(before, tick, Vector3.INF) if domain_model != null else Vector3.INF
	var rotor_state := rotor_snapshot()
	var result := hold_dynamics(before + offset, hold_anchor, tick, delta, motion_velocity, Vector3.ZERO, forecast, rotor_state)
	commit_rotor_state(rotor_state)
	result.position = Vector3(result.position) - offset
	return result

func current_control_position() -> Vector3:
	return drone.global_position + execution_guard_offset()

func drift_is_safe(pos: Vector3, candidate: Vector3, allow_nfz: bool, guard_offset: Vector3 = Vector3.ZERO) -> bool:
	if not is_instance_valid(grid_manager):
		return true
	var from_cell: Vector3i = grid_manager.world_to_grid(pos + guard_offset)
	var to_cell: Vector3i = grid_manager.world_to_grid(candidate + guard_offset)
	if from_cell == to_cell:
		return true
	if estimated_policy():
		return grid_manager.policy_trace_safe(from_cell, to_cell, allow_nfz, drone.drone_id)
	return grid_manager.is_straight_path_safe(from_cell, to_cell, allow_nfz)

func predict_hold_path(start: Vector3, ticks: int, first_tick: int) -> Array:
	var points: Array = [start]
	var cursor := start
	var anchor := hold_anchor if hold_anchor_valid and not has_target else start
	var air_velocity := motion_velocity
	if estimated_policy() and domain_model != null:
		air_velocity = domain_model.estimated_velocity(drone.drone_id, motion_velocity)
	var forecast := wind_forecast(start)
	var dt := Engine.time_scale / Engine.physics_ticks_per_second
	var rotor_state := rotor_snapshot()
	for step in range(ticks):
		var held: Dictionary = hold_dynamics(cursor, anchor, first_tick + step, dt, air_velocity, Vector3.ZERO, forecast, rotor_state)
		cursor = held.position
		air_velocity = held.air_velocity
		points.append(cursor)
	return points

# Shared execution and prediction model. Crosswind displaces the vehicle
# perpendicular to its requested edge, with bounded position feedback.
func domain_motion_step(pos: Vector3, target: Vector3, speed: float, tick: int, delta: float, air_velocity: Vector3 = Vector3.INF, guard_offset: Vector3 = Vector3.ZERO, forecast: Vector3 = Vector3.INF, rotor_state: Dictionary = {}) -> Dictionary:
	if physical_wind_preview():
		var wind := preview_wind_velocity(pos, tick)
		var desired_ground := (target - pos) / maxf(delta, 0.000001)
		var command := (desired_ground - wind).limit_length(effective_speed())
		var ground := command + wind
		var candidate := pos + ground * delta
		# Snap only when the target is reachable within the airspeed limit.
		if desired_ground.distance_to(wind) <= effective_speed():
			candidate = target
		if preview_drift_safe(pos, candidate):
			return {"position": candidate, "speed": command.length(), "air_velocity": command, "intervention": false}
		var swept := strong_preview_drift(pos, tick, delta, command)
		return {"position": swept.position, "speed": command.length(), "air_velocity": command, "intervention": swept.intervention}
	var step: Dictionary
	if domain_model.has_source("motion"):
		var previous := (target - pos).normalized() * speed if air_velocity == Vector3.INF else air_velocity
		step = inertial_step(pos, target, previous, tick, delta, forecast, rotor_state)
	else:
		var direction := (target - pos).normalized()
		var wind := model_wind(pos, tick, forecast)
		var travel := effective_speed() * clampf(1.0 + wind.dot(direction), 0.85, 1.15) * delta
		step = {"position": pos.move_toward(target, travel), "speed": 0.0}
		step.air_velocity = Vector3.ZERO
	# A prior hold or crosswind may have displaced the vehicle off the
	# commanded centerline. Check the actual swept grid segment as well.
	if not drift_is_safe(pos, step.position, _allow_nfz, guard_offset):
		return {"position": pos, "speed": 0.0, "air_velocity": Vector3.ZERO, "intervention": true}
	if not domain_model.has_source("wind"):
		return step
	var offset := target - pos
	var distance := offset.length()
	if distance < 0.000001:
		return step
	var axis := offset / distance
	var wind: Vector3 = model_wind(pos, tick, forecast)
	var crosswind := wind - axis * wind.dot(axis)
	var displacement := crosswind * wind_velocity_scale * delta
	# Keep the final approach convergent and avoid stepping beyond the target.
	displacement *= minf(1.0, distance / maxf(effective_speed() * delta, 0.000001))
	if Vector3(step.position) == target:
		return step
	var candidate: Vector3 = Vector3(step.position) + displacement
	# Keep the disturbance inside the currently permitted grid edge.
	if not drift_is_safe(pos, candidate, _allow_nfz, guard_offset):
		step.intervention = true
		return step
	step.position = candidate
	return step

# Position and velocity feedback provide a damped approach to each waypoint.
func inertial_step(pos: Vector3, target: Vector3, previous: Vector3, tick: int, delta: float, forecast: Vector3 = Vector3.INF, rotor_state: Dictionary = {}) -> Dictionary:
	var offset := target - pos
	var distance := offset.length()
	if delta <= 0.0:
		return {"position": pos, "speed": previous.length(), "air_velocity": previous}
	if distance < 0.000001:
		# A waypoint may coincide with the current position while the airframe
		# still has momentum. Integrate braking through the same rotor model.
		var acceleration := float(domain_model.vehicles.get(drone.drone_id, {}).get("acceleration", 2500.0))
		var braking := rotor_velocity_step(previous, Vector3.ZERO, acceleration, delta, rotor_state)
		return {"position": pos + braking * delta, "speed": braking.length(), "air_velocity": braking}
	var direction := offset / distance
	var acceleration := float(domain_model.vehicles.get(drone.drone_id, {}).get("acceleration", 2500.0))
	var wind: Vector3 = model_wind(pos, tick, forecast)
	var limit := effective_speed() * clampf(1.0 + wind.dot(direction), 0.85, 1.15)
	var braking_speed := sqrt(pow(acceleration * delta, 2.0) + 2.0 * acceleration * distance) - acceleration * delta
	var desired := direction * minf(minf(limit, braking_speed), distance * 2.0)
	var next_velocity := rotor_velocity_step(previous, desired, acceleration, delta, rotor_state)
	var current_accel: Vector3 = rotor_state.get("acceleration", rotor_acceleration)
	if distance < 0.002 and next_velocity.length() < 0.05 and current_accel.length() < 1.0:
		if not rotor_state.is_empty():
			rotor_state.acceleration = Vector3.ZERO
		return {"position": target, "speed": 0.0, "air_velocity": Vector3.ZERO}
	return {"position": pos + next_velocity * delta, "speed": next_velocity.length(), "air_velocity": next_velocity}

func rotor_snapshot() -> Dictionary:
	return {"acceleration": rotor_acceleration, "orientation": rotor_orientation, "angular_velocity": rotor_angular_velocity, "motors": rotor_motors.duplicate()}

func commit_rotor_state(state: Dictionary) -> void:
	rotor_acceleration = state.acceleration
	rotor_orientation = state.get("orientation", Quaternion.IDENTITY)
	rotor_angular_velocity = state.get("angular_velocity", Vector3.ZERO)
	rotor_motors = state.get("motors", PackedFloat32Array())

func rotor_velocity_step(previous: Vector3, desired: Vector3, acceleration: float, delta: float, rotor_state: Dictionary) -> Vector3:
	if delta <= 0.0:
		return previous
	var state := rotor_state if not rotor_state.is_empty() else rotor_snapshot()
	var gravity := acceleration * 0.75
	var orientation: Quaternion = state.get("orientation", Quaternion.IDENTITY)
	var angular: Vector3 = state.get("angular_velocity", Vector3.ZERO)
	var motors: PackedFloat32Array = state.get("motors", PackedFloat32Array())
	if motors.size() != 4:
		motors = PackedFloat32Array([gravity / 4.0, gravity / 4.0, gravity / 4.0, gravity / 4.0])
	# Limit the controller's requested acceleration as well as the vehicle's
	# physical maximum. A large sampled maximum otherwise drives the delayed
	# attitude loop into oscillation near short waypoints.
	var command := ((desired - previous) * 4.0).limit_length(minf(acceleration, maxf(2.0, effective_speed() * 4.0)))
	var requested := command + Vector3.UP * gravity
	var vertical := maxf(requested.y, gravity * 0.1)
	var lateral := Vector3(requested.x, 0.0, requested.z).limit_length(vertical * tan(MAX_TILT_RADIANS))
	requested = (lateral + Vector3.UP * vertical).limit_length(gravity * 2.0)
	var up: Vector3 = orientation * Vector3.UP
	var axis := up.cross(requested.normalized())
	var desired_angular := (axis * 12.0).limit_length(ATTITUDE_RATE)
	var torque := (desired_angular - angular) * 8.0
	# X configuration. Motor thrust is expressed in acceleration units.
	var arms := [Vector3(1, 0, 1), Vector3(-1, 0, 1), Vector3(-1, 0, -1), Vector3(1, 0, -1)]
	var response := 1.0 - exp(-delta / ROTOR_RESPONSE_SECONDS)
	var total := 0.0
	var actual_torque := Vector3.ZERO
	for i in range(4):
		var arm: Vector3 = arms[i]
		var world_moment: Vector3 = orientation * arm.cross(Vector3.UP)
		var motor_command := clampf(requested.length() / 4.0 + torque.dot(world_moment) * gravity / 160.0, 0.0, gravity / 2.0)
		motors[i] = lerpf(motors[i], motor_command, response)
		total += motors[i]
		actual_torque += world_moment * motors[i]
	angular = (angular + actual_torque * (160.0 / maxf(gravity, 0.001)) * delta).limit_length(ATTITUDE_RATE)
	var rotation := angular.length() * delta
	if rotation > 0.000001:
		orientation = (Quaternion(angular.normalized(), rotation) * orientation).normalized()
	var new_up: Vector3 = orientation * Vector3.UP
	var tilt := Vector3.UP.angle_to(new_up)
	if tilt > MAX_TILT_RADIANS:
		var bounded := Vector3.UP.slerp(new_up, MAX_TILT_RADIANS / tilt).normalized()
		orientation = (Quaternion(new_up, bounded) * orientation).normalized()
		angular = Vector3.ZERO
		new_up = bounded
	var net_accel := new_up * total - Vector3.UP * gravity
	state.acceleration = net_accel
	state.orientation = orientation
	state.angular_velocity = angular
	state.motors = motors
	return previous + net_accel * delta

func prediction_tick() -> int:
	return domain_model.tick if domain_model != null and domain_model.active else 0

func conservative_tick_distance() -> float:
	var distance := effective_speed() * Engine.time_scale / Engine.physics_ticks_per_second
	return distance * 0.35 if domain_model != null and domain_model.active else distance

func prediction_horizon(distance: float, segments: int) -> int:
	var dt := Engine.time_scale / Engine.physics_ticks_per_second
	if domain_model == null or not domain_model.has_source("motion"):
		return maxi(2, ceili(distance / maxf(conservative_tick_distance(), 0.000001)) + segments)
	# Include attitude slew, braking and settling at each waypoint.
	return clampi(ceili((distance / maxf(effective_speed(), 0.001) + 12.0 * segments) / maxf(dt, 0.000001)), 2, 3600)

func _physics_process(delta: float) -> void:
	if not is_instance_valid(drone):
		return
	if landed:
		velocity = Vector3.ZERO
		last_position = drone.global_position
		return

	if rl_mode and has_target:
		_fly_along_path(delta)
	elif rl_mode:
		if not hold_anchor_valid:
			hold_anchor = drone.global_position
			hold_anchor_valid = true
		var before := drone.global_position
		var held: Dictionary = execute_hold(before, prediction_tick(), delta)
		if domain_model != null and domain_model.has_source("wind"):
			wind_displacement += domain_model.wind_at(before, prediction_tick()).length() * wind_velocity_scale * delta
		if recovery_active:
			stopping_distance += before.distance_to(held.position)
			recovery_seconds += delta
			if Vector3(held.air_velocity).length() < 0.05:
				recovery_active = false
		drone.global_position = held.position
		motion_velocity = held.air_velocity
		if held.get("intervention", false):
			safety_interventions += 1
		episode_distance += before.distance_to(drone.global_position)
	velocity = (drone.global_position - last_position) / maxf(delta, 0.0001)
	last_position = drone.global_position


# =========================================================
# TRAJECTORY EXECUTION
# =========================================================

# Use the general pathfinder for callers that allow detours.
func set_trajectory_batch(
	targets: Array[Vector3i],
	execute_count: int = 3
) -> bool:
	if landed:
		return false
	if not is_instance_valid(drone) or not is_instance_valid(grid_manager):
		return false

	last_plan_rejected = false

	var new_path: Array[Vector3] = []
	var cursor: Vector3i = grid_manager.world_to_grid(drone.global_position)

	var count: int = mini(execute_count, targets.size())
	if count <= 0:
		last_plan_rejected = true
		return false

	for i in range(count):
		var target: Vector3i = targets[i]

		var route := grid_manager.find_path(cursor, target)
		if route.is_empty():
			last_plan_rejected = true
			return false

		# A* includes the starting center. Consecutive duplicates add no movement.
		for point_index in range(1, route.size()):
			new_path.append(route[point_index])
		cursor = target

	# Publish a replacement only after every requested leg has succeeded.
	if new_path.is_empty():
		cancel_current_target()
		return true
	waypoint_elapsed = 0.0
	waypoint_initialized = false
	current_path = new_path
	_edge_start = grid_manager.world_to_grid(drone.global_position)
	_allow_nfz = false
	actions_taken += 1
	motion_wait = domain_model.response_ticks(drone.drone_id) if domain_model != null and domain_model.active else 0
	has_target = true
	current_target_pos = current_path[0]

	return true


# Compatibility with scripts that still call perform_action().
func perform_action(target_coord: Vector3i) -> void:
	var targets: Array[Vector3i] = [target_coord]
	set_trajectory_batch(targets, 1)

func start_direct_segment(target: Vector3i, allow_nfz: bool = false) -> bool:
	if landed:
		return false
	if not is_instance_valid(drone) or not is_instance_valid(grid_manager):
		last_plan_rejected = true
		return false
	var cursor: Vector3i = grid_manager.world_to_grid(current_control_position())
	var route: Array[Vector3i] = []
	if estimated_policy():
		if grid_manager.policy_trace_safe(cursor, target, allow_nfz, drone.drone_id):
			route = [cursor, target]
	else:
		route = grid_manager.trace_direct_cells(cursor, target, allow_nfz)
	if route.size() < 2:
		last_plan_rejected = true
		return false

	waypoint_elapsed = 0.0
	waypoint_initialized = false
	_edge_start = cursor
	_allow_nfz = allow_nfz
	current_path.clear()
	for index in range(1, route.size()):
		current_path.append(grid_manager.grid_to_world(route[index]))
	current_target_pos = current_path[0]
	actions_taken += 1
	motion_wait = domain_model.response_ticks(drone.drone_id) if domain_model != null and domain_model.active else 0
	last_plan_rejected = false
	has_target = true
	return true


# =========================================================
# PATH FOLLOWING
# =========================================================

func _fly_along_path(delta: float) -> void:
	if domain_model != null and domain_model.has_source("motion"):
		waypoint_elapsed += delta
		if waypoint_elapsed > WAYPOINT_TIMEOUT_SECONDS:
			waypoint_timeouts += 1
			cancel_current_target(true)
			return
	if current_path.is_empty():
		_finish_batch()
		return

	if motion_wait > 0:
		motion_wait -= 1
		response_lag_seconds += delta
		var before := drone.global_position
		var held: Dictionary = execute_hold(before, prediction_tick(), delta)
		drone.global_position = held.position
		motion_velocity = held.air_velocity
		if held.get("intervention", false):
			safety_interventions += 1
		episode_distance += before.distance_to(drone.global_position)
		return

	var target := current_path[0]
	var destination := grid_manager.world_to_grid(target)
	var edge_safe: bool = grid_manager.policy_trace_safe(_edge_start, destination, _allow_nfz, drone.drone_id) if estimated_policy() else grid_manager.is_straight_path_safe(_edge_start, destination, _allow_nfz)
	if not edge_safe:
		cancel_current_target(true)
		return

	var control_before := current_control_position()
	if not waypoint_initialized:
		waypoint_origin = control_before
		waypoint_initialized = true
	var direction := target - control_before
	if not direction.is_zero_approx():
		set_sensor_heading(direction)
	# move_toward clamps to the center on the final tick. A fixed world-space
	# tolerance could finish on the wrong side of a voxel face.
	var before := drone.global_position
	var arrived := false
	if domain_model != null and domain_model.active:
		var forecast: Vector3 = domain_model.wind_at(before, domain_model.tick) if estimated_policy() else Vector3.INF
		var rotor_state := rotor_snapshot()
		var step: Dictionary = domain_motion_step(control_before, target, motion_speed, domain_model.tick, delta, motion_velocity, Vector3.ZERO, forecast, rotor_state)
		commit_rotor_state(rotor_state)
		drone.global_position = before + Vector3(step.position) - control_before
		arrived = step.position == target
		motion_speed = step.speed
		motion_velocity = step.air_velocity
		if step.get("intervention", false):
			safety_interventions += 1
	else:
		drone.global_position = before.move_toward(target, maxf(0.0, effective_speed() * delta))
		arrived = drone.global_position == target
	episode_distance += before.distance_to(drone.global_position)
	if domain_model != null and domain_model.has_source("communications") and not before.is_equal_approx(drone.global_position):
		var controller = drone.get_node_or_null("AIController3D")
		if controller != null and controller.has_method("record_realized_motion"):
			controller.record_realized_motion()
	record_tracking(current_control_position(), target, delta)
	if domain_model != null and domain_model.has_source("wind"):
		var wind: Vector3 = domain_model.wind_at(before, domain_model.tick)
		wind_displacement += wind.length() * wind_velocity_scale * delta
	if not arrived:
		return

	_edge_start = destination
	waypoint_elapsed = 0.0
	waypoint_initialized = false
	if domain_model == null or not domain_model.has_source("motion"):
		motion_velocity = Vector3.ZERO
		motion_speed = 0.0
	current_path.pop_front()
	if current_path.is_empty():
		_finish_batch()
	else:
		current_target_pos = current_path[0]


func _finish_batch() -> void:
	motion_speed = 0.0
	hold_anchor = current_control_position()
	hold_anchor_valid = true
	if domain_model == null or not domain_model.has_source("motion"):
		motion_velocity = Vector3.ZERO
	current_path.clear()
	has_target = false
	current_target_pos = hold_anchor

func can_land_at(target: Vector3, position_tolerance: float = 0.1, speed_limit: float = 1.0, tilt_limit: float = 0.15) -> bool:
	if not is_instance_valid(drone) or has_target:
		return false
	var tilt := Vector3.UP.angle_to(rotor_orientation * Vector3.UP)
	return current_control_position().distance_to(target) <= position_tolerance and motion_velocity.length() <= speed_limit and velocity.length() <= speed_limit and tilt <= tilt_limit and rotor_angular_velocity.length() <= 0.2

func mark_landed() -> void:
	landed = true
	current_path.clear()
	has_target = false
	motion_velocity = Vector3.ZERO
	motion_speed = 0.0
	rotor_acceleration = Vector3.ZERO
	rotor_orientation = Quaternion.IDENTITY
	rotor_angular_velocity = Vector3.ZERO
	rotor_motors = PackedFloat32Array()
	velocity = Vector3.ZERO
	motion_wait = 0


func cancel_current_target(blocked: bool = false) -> void:
	if has_target:
		interrupted_steps += 1
		recovery_origin = current_control_position()
		recovery_active = motion_velocity.length() > 0.05
		stopping_distance = 0.0
	waypoint_elapsed = 0.0
	waypoint_initialized = false
	motion_speed = 0.0
	if domain_model == null or not domain_model.has_source("motion"):
		motion_velocity = Vector3.ZERO
	motion_wait = 0
	current_path.clear()
	has_target = false
	velocity = Vector3.ZERO
	if is_instance_valid(drone):
		hold_anchor = current_control_position()
		hold_anchor_valid = true
		current_target_pos = hold_anchor
		last_position = drone.global_position
	# A controller can still have outstanding commitments between movements.
	navigation_cancelled.emit(blocked)


func set_sensor_heading(direction: Vector3) -> void:
	if direction.is_zero_approx():
		return
	sensor_heading = direction.normalized()
	if is_instance_valid(airframe):
		# Rotate the mesh only. The scanner already reads heading in world coordinates.
		var up := Vector3.FORWARD if absf(sensor_heading.dot(Vector3.UP)) > 0.99 else Vector3.UP
		var heading_basis := Basis.looking_at(sensor_heading, up)
		if domain_model != null and domain_model.has_source("motion"):
			var tilted_up := rotor_orientation * Vector3.UP
			heading_basis = Basis(Quaternion(Vector3.UP, tilted_up)) * heading_basis
		airframe.global_basis = heading_basis * Basis.from_scale(airframe_scale)


func reset_rl_stats() -> void:
	preview_drift_direction = Vector3.ZERO
	preview_wind_interval = -2147483648
	preview_slide_side = 0
	waypoint_elapsed = 0.0
	waypoint_initialized = false
	tracking_samples.clear()
	tracking_sample_count = 0
	interrupted_steps = 0
	waypoint_timeouts = 0
	response_lag_seconds = 0.0
	stopping_distance = 0.0
	wind_displacement = 0.0
	recovery_seconds = 0.0
	recovery_active = false
	landed = false
	landing_approach = false
	rotor_acceleration = Vector3.ZERO
	rotor_orientation = Quaternion.IDENTITY
	rotor_angular_velocity = Vector3.ZERO
	rotor_motors = PackedFloat32Array()
	episode_distance = 0.0
	set_sensor_heading(Vector3.FORWARD)
	cancel_current_target()
	motion_velocity = Vector3.ZERO
	safety_interventions = 0
	actions_taken = 0
	last_plan_rejected = false


func get_observation() -> Dictionary:
	return {
		"has_target": has_target,
		"current_target": current_target_pos,
		"velocity": velocity,
		"actions_taken": actions_taken
	}
