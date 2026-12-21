extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var scene = preload("res://scenes/swarm_test.tscn").instantiate()
	root.add_child(scene)
	var hashes := {}
	for profile in range(100):
		scene.set_training_seed(8000000 + profile)
		scene.configure_training({"scenario": "forest", "forest_profile": str(profile), "nfz_count": "0"})
		var swarm = scene.get_node("Swarm Controller")
		var first: String = swarm._layout_digest()
		if hashes.has(first) or scene.get_node("NoFlyZoneManager").num_zones != 0:
			push_error("Duplicate layout or NFZ in forest profile %d" % profile)
			quit(1)
			return
		hashes[first] = true
		swarm.reset_environment()
		if first != swarm._layout_digest():
			push_error("Forest profile %d changed on reset" % profile)
			quit(1)
			return
	print("Passed 100 distinct, repeatable forest layouts without NFZ.")
	quit()
