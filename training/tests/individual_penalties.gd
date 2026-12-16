extends SceneTree

class SharedState extends Node:
	var last_failure_reason := ""

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var shared := SharedState.new()
	root.add_child(shared)
	var controller_script = preload("res://scripts/ai_controller_3d.gd")
	var failed = controller_script.new()
	var other = controller_script.new()
	failed.swarm_controller = shared
	other.swarm_controller = shared
	var valid := true
	for event in ["obstacle", "teammate", "battery"]:
		failed.hit_obstacle = event == "obstacle"
		failed.hit_teammate = event == "teammate"
		failed.battery_depleted = event == "battery"
		shared.last_failure_reason = {
			"obstacle": "Obstacle Collision",
			"teammate": "Teammate Collision",
			"battery": "Battery Depleted",
		}[event]
		valid = valid and failed._get_failure_penalty() > 0 and other._get_failure_penalty() == 0
	failed.free()
	other.free()
	shared.queue_free()
	if valid:
		print("Passed individual terminal penalties")
	else:
		push_error("Terminal penalties leaked to another drone")
	quit(0 if valid else 1)
