extends SceneTree

const Controller = preload("res://scripts/ai_controller_3d.gd")
const Domain = preload("res://scripts/domain_randomization.gd")

func _initialize() -> void:
	var controller = Controller.new()
	var valid := true
	for mode in ["trajectory", "adjacent26", "bounded_routes", "discrete"]:
		for graph in [false, true]:
			controller.action_mode = mode
			controller.graph_observations = graph
			controller.observation_ages = false
			var legacy: int = controller.get_expected_observation_size()
			controller.observation_ages = true
			valid = valid and controller.get_expected_observation_size() == legacy + 1 + controller.max_tracked_teammates
	controller.free()
	if valid:
		print("Passed observation age dimensions")
	else:
		push_error("Observation age dimension mismatch")
	quit(0 if valid else 1)
