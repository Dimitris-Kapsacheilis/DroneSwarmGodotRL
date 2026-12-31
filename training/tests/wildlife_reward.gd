extends SceneTree

const Animal = preload("res://scripts/maps/wildlife.gd")
class MovingBox extends Node3D:
	var velocity := Vector3.ZERO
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
	var ai = drone.get_node("AIController3D")
	ai.configure_actions("adjacent26", 1, 1, 1)
	drone.reset_flight_state(Vector3(5.5, 5.5, 5.5))
	var bird = Animal.new()
	bird.setup("bird", Vector3(7, 5.5, 5.5), 0.0, Vector3(30, 30, 30))
	scene.add_child(bird)
	bird.global_position = Vector3(7, 5.5, 5.5)
	bird.velocity = Vector3.ZERO
	var stationary: float = ai._obstacle_risk_cost()
	bird.velocity = Vector3.LEFT * 2.0
	var approaching: float = ai._obstacle_risk_cost()
	bird.velocity = Vector3.RIGHT * 2.0
	var receding: float = ai._obstacle_risk_cost()
	check(approaching > stationary and is_equal_approx(stationary, receding), "Closing motion must increase risk")
	bird.global_position = Vector3(20, 5.5, 5.5)
	check(is_zero_approx(ai._obstacle_risk_cost()), "Distant wildlife must have zero cost")
	var generic := MovingBox.new()
	scene.add_child(generic)
	generic.position = Vector3(7, 5.5, 5.5)
	generic.add_to_group("obstacles")
	check(ai._obstacle_risk_cost() > 0.0, "Generic non-animal obstacles must incur risk")
	generic.velocity = Vector3.LEFT * 2.0
	var generic_approaching: float = ai._obstacle_risk_cost()
	generic.velocity = Vector3.RIGHT * 2.0
	check(generic_approaching > ai._obstacle_risk_cost(), "Generic obstacle closing speed must affect risk")
	generic.free()
	ai.observation_ages = true
	var obs: Array[float] = ai.get_obs().obs
	check(obs.size() == ai.get_expected_observation_size(), "Age-enabled observation size")
	for i in range(obs.size() - 27, obs.size()):
		check(obs[i] == 0.0 or obs[i] == 1.0, "Final 27 entries must be exact mask bits")
	check(obs[obs.size() - 27 + 6] == 1.0, "Hold mask bit must be available")
	check(ai.obstacle_risk_weight == 0.0, "Wildlife shaping defaults off")
	if failures == 0:
		print("Passed wildlife reward and age/mask checks")
	scene.queue_free()
	quit(1 if failures else 0)
