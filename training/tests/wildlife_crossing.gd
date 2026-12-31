extends SceneTree

const Animal = preload("res://scripts/maps/wildlife.gd")
var failures := 0

func check(condition: bool, message: String) -> void:
	if not condition:
		failures += 1
		push_error(message)

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var scene = load("res://scenes/swarm_test.tscn").instantiate()
	scene.get_node("Obstacles").spawn_count = 0
	scene.get_node("NoFlyZoneManager").num_zones = 0
	root.add_child(scene)
	current_scene = scene
	var drone = scene.get_node("Swarm Controller").drones[0]
	drone.reset_flight_state(Vector3(8, 5, 6))
	var ai = drone.get_node("AIController3D")
	ai.configure_actions("adjacent26", 1, 1, 1)
	ai.mpc_prediction_seconds = 4.0
	ai.navigator.flight_speed = 0.5
	ai.mpc_dynamic_prediction_samples = 1
	var bird = Animal.new()
	bird.setup("bird", Vector3(12, 5, 10), 0.0, Vector3(30, 30, 30))
	scene.add_child(bird)
	bird.global_position = Vector3(10, 5, 10)
	var start := Vector3(8, 5, 6)
	var end := Vector3(10, 5, 6)
	bird.velocity = Vector3.ZERO
	var stationary: Vector2 = ai._evaluate_dynamic_clearance(start, end, 0, [bird], [])
	bird.velocity = Vector3(0, 0, -1)
	var crossing: Vector2 = ai._evaluate_dynamic_clearance(start, end, 0, [bird], [])
	check(stationary.y > 0.0, "Stationary obstacle should leave this segment clear")
	check(crossing.y < 0.0, "Velocity forecast should detect a crossing at the endpoint")
	# Both endpoints are clear. A single time sample would miss this crossing.
	bird.global_position = Vector3(9, 5, 8)
	bird.velocity = Vector3(0, 0, -2)
	var between: Vector2 = ai._evaluate_dynamic_clearance(start, end, 0, [bird], [])
	check(between.y < 0.0, "Continuous relative motion must detect an intermediate crossing")
	bird.global_position = Vector3(10, 5, 10)
	bird.velocity = Vector3(0, 0, -1)
	var crossing_obs: Array[float] = ai.get_obs().obs
	var obstacle_offset: int = 11 + ai.max_tracked_frontiers * 3 + ai.max_tracked_nfz * 3
	check(is_equal_approx(crossing_obs[obstacle_offset + 5], (-1.0 - ai._get_drone_velocity().z) / ai.obstacle_velocity_reference),
		"Observation must expose wildlife velocity rather than a stale generic tag")
	bird.velocity = Vector3(0, 0, 1)
	var receding: Vector2 = ai._evaluate_dynamic_clearance(start, end, 0, [bird], [])
	check(receding.y > 0.0, "Receding obstacle should leave this segment clear")
	var obs: Array[float] = ai.get_obs().obs
	check(obs.size() == ai.get_expected_observation_size(), "Observation shape must remain valid")
	print("Passed wildlife crossing forecast checks: stationary=%s crossing=%s receding=%s" % [stationary.y, crossing.y, receding.y])
	scene.queue_free()
	quit(1 if failures else 0)
