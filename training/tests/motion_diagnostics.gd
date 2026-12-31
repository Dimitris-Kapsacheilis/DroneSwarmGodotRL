extends SceneTree

const Navigator = preload("res://scripts/navigator.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var nav = Navigator.new()
	nav.drone = Node3D.new()
	root.add_child(nav.drone)
	nav.record_tracking(Vector3.ZERO, Vector3(10, 0, 0), 0.1)
	nav.record_tracking(Vector3(5, 2, 0), Vector3(10, 0, 0), 0.1)
	var stats: Dictionary = nav.motion_diagnostics()
	assert(stats.tracking_samples == 2)
	assert(is_equal_approx(stats.tracking_p95, 2.0))
	assert(is_equal_approx(stats.tracking_max, 2.0))
	nav.has_target = true
	nav.motion_velocity = Vector3.RIGHT
	nav.cancel_current_target(true)
	stats = nav.motion_diagnostics()
	assert(stats.interrupted_steps == 1 and stats.recovering)
	nav.reset_rl_stats()
	assert(nav.motion_diagnostics().tracking_samples == 0)
	nav.drone.free()
	nav.free()
	print("Passed motion diagnostics")
	quit()
