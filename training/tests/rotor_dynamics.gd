extends SceneTree

const Domain = preload("res://scripts/domain_randomization.gd")
const Navigator = preload("res://scripts/navigator.gd")

class Vehicle extends Node3D:
	var drone_id := 0

func _initialize() -> void:
	var vehicle := Vehicle.new()
	var nav = Navigator.new()
	var model = Domain.new()
	model.enabled = true
	model.clean_fraction = 0.0
	model.sources = ["motion"]
	model.reset(42, 1, 1)
	nav.drone = vehicle
	nav.domain_model = model
	var state := {"acceleration": Vector3.ZERO}
	var result: Dictionary = nav.inertial_step(Vector3.ZERO, Vector3(100, 0, 0), Vector3.ZERO, 0, 1.0 / 60.0, Vector3.INF, state)
	assert(Vector3(result.air_velocity).x > 0.0)
	assert(Vector3(state.acceleration).x > 0.0)
	assert(state.motors.size() == 4 and state.orientation is Quaternion)
	assert(Vector3(state.angular_velocity).length() > 0.0)
	assert(absf(state.motors[0] - state.motors[1]) > 0.0001)
	for thrust: float in state.motors:
		assert(thrust >= 0.0)
	var acceleration := float(model.vehicles[0].acceleration)
	assert(Vector3(state.acceleration).length() < acceleration)
	var gravity := acceleration * 0.75
	var thrust: Vector3 = Vector3(state.acceleration) + Vector3.UP * gravity
	assert(Vector3.UP.angle_to(thrust) <= Navigator.MAX_TILT_RADIANS + 0.0001)
	assert(Vector3.UP.angle_to(thrust) <= Navigator.ATTITUDE_RATE / 60.0 + 0.0001)
	nav.has_target = true
	nav.motion_wait = 0
	var path: Array = nav.predict_path(Vector3.ZERO, [Vector3(100, 0, 0)], 2, 0)
	assert(nav.rotor_motors.is_empty() and nav.rotor_orientation == Quaternion.IDENTITY, "Prediction must not mutate live motors")
	var replay := {"acceleration": Vector3.ZERO}
	var cursor := Vector3.ZERO
	var velocity := Vector3.ZERO
	for i in range(2):
		var step: Dictionary = nav.inertial_step(cursor, Vector3(100, 0, 0), velocity, i, 1.0 / 60.0, Vector3.INF, replay)
		cursor = step.position
		velocity = step.air_velocity
		assert(cursor.is_equal_approx(path[i + 1]))
	for i in range(1000):
		var step: Dictionary = nav.inertial_step(cursor, Vector3(100, 0, 0), velocity, i, 1.0 / 60.0, Vector3.INF, replay)
		cursor = step.position
		velocity = step.air_velocity
		if cursor == Vector3(100, 0, 0):
			break
	assert(cursor == Vector3(100, 0, 0), "Waypoint must converge")
	for target: Vector3 in [Vector3.RIGHT, Vector3(1, 1, 1), Vector3(100, 0, 0)]:
		var horizon: int = nav.prediction_horizon(target.length(), 1)
		var forecast: Array = nav.predict_path(Vector3.ZERO, [target], horizon, 0)
		assert(Vector3(forecast.back()).distance_to(target) < 0.01, "Forecast must cover settling")
	var hold_path: Array = nav.predict_hold_path(Vector3.ZERO, 3, 0)
	var hold_state := {"acceleration": Vector3.ZERO}
	var hold_pos := Vector3.ZERO
	var hold_velocity := Vector3.ZERO
	for i in range(3):
		var held: Dictionary = nav.hold_dynamics(hold_pos, Vector3.ZERO, i, 1.0 / 60.0, hold_velocity, Vector3.ZERO, Vector3.INF, hold_state)
		hold_pos = held.position
		hold_velocity = held.air_velocity
		assert(hold_pos.is_equal_approx(hold_path[i + 1]))
	nav.mark_landed()
	assert(nav.landed and nav.motion_velocity == Vector3.ZERO)
	nav.free()
	vehicle.free()
	print("Passed rotor dynamics checks")
	quit()
