extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var scene = preload("res://scenes/swarm_test.tscn").instantiate()
	root.add_child(scene)
	scene.configure_training({"mission": "coverage"})
	var controller = scene.get_node("Swarm Controller").drones[0].get_node("AIController3D")
	var reward_type = preload("res://scripts/ai_controller_3d.gd")
	var valid := is_equal_approx(reward_type.coverage_speed_reward(2000, 0, 10000), 2000.0)
	valid = valid and is_equal_approx(reward_type.coverage_speed_reward(2000, 5000, 10000), 500.0)
	valid = valid and is_zero_approx(reward_type.coverage_speed_reward(2000, 12000, 10000))
	controller.coverage_time_coefficient = 0.00005
	controller.hit_obstacle = true
	controller.get_reward() # Consume initial discoveries.
	var before: float = controller.get_reward()
	var after: float = controller.get_reward()
	if absf((before - after) - 0.00005) >= 0.00001:
		print("Time cost difference: ", before - after, " rewards ", before, " ", after)
		valid = false
	if valid:
		print("Passed coverage time cost and bounded speed bonus.")
	else:
		push_error("Coverage reward calculation failed")
	quit(0 if valid else 1)
