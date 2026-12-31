extends SceneTree
# Counterfactual, one-decision probes using the simulator's actual observations.
const Tag = preload("res://scripts/ObstacleTag.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var options := {}
	for arg in OS.get_cmdline_user_args():
		var pair := arg.split("=", true, 1)
		if pair.size() == 2:
			options[pair[0]] = pair[1]
	var output: String = options.get("output", "")
	if output.is_empty():
		push_error("Pass -- output=PATH seeds=9000001,9000002")
		quit(1)
		return
	var file := FileAccess.open(output, FileAccess.WRITE)
	if file == null:
		push_error("Cannot open output")
		quit(1)
		return
	var scene = load("res://scenes/swarm_test.tscn").instantiate()
	scene.get_node("Obstacles").spawn_count = 0
	scene.get_node("NoFlyZoneManager").num_zones = 0
	root.add_child(scene)
	current_scene = scene
	var swarm = scene.get_node("Swarm Controller")
	var drone = swarm.drones[0]
	var ai = drone.get_node("AIController3D")
	ai.configure_actions("adjacent26", 1, 1, 1)
	# A one-unit-per-second fixture gives the obstacle realistic crossing speeds.
	ai.navigator.flight_speed = 1.0
	swarm.drones[1].reset_flight_state(Vector3(25.5, 20.5, 25.5))
	swarm.drones[2].reset_flight_state(Vector3(25.5, 22.5, 25.5))
	var body := StaticBody3D.new()
	var collider := CollisionShape3D.new()
	var sphere := SphereShape3D.new()
	sphere.radius = 0.15
	collider.shape = sphere
	body.add_child(collider)
	scene.add_child(body)
	body.add_to_group("obstacles")
	var tag = Tag.new()
	tag.name = "ObstacleTag"
	tag.bounding_radius = 0.15
	body.add_child(tag)
	var seeds: String = options.get("seeds", "9000001,9000002")
	for seed_text in seeds.split(",", false):
		var rng := RandomNumberGenerator.new()
		rng.seed = int(seed_text)
		var start := Vector3(rng.randi_range(7, 17) + 0.5, rng.randi_range(5, 12) + 0.5, rng.randi_range(7, 17) + 0.5)
		drone.reset_flight_state(start)
		var side := 1.0 if rng.randf() > 0.5 else -1.0
		var cell: Vector3i = ai._get_current_grid_pos()
		var end: Vector3 = scene.get_node("GridManager").grid_to_world(cell + Vector3i.RIGHT)
		var tick := maxf(Engine.time_scale / Engine.physics_ticks_per_second, 0.000001)
		var duration := maxf(1.0, ceilf(start.distance_to(end) / maxf(ai.navigator.effective_speed(), 0.001) / tick)) * tick
		var lateral := rng.randf_range(2.0, 3.0)
		body.global_position = start + Vector3(rng.randf_range(0.9, 1.1), 0, side * lateral)
		for kind in ["crossing", "receding", "stationary"]:
			tag.estimated_velocity = Vector3(0, 0, -side * 2.0 * lateral / duration) if kind == "crossing" else (Vector3(0, 0, side * 2.0 * lateral / duration) if kind == "receding" else Vector3.ZERO)
			var obs: Array[float] = ai.get_obs().obs
			var actions := []
			for action in range(27):
				var offset: Vector3i = ai._adjacent_offset(action)
				var target: Vector3 = scene.get_node("GridManager").grid_to_world(cell + offset)
				var clearance: Vector2 = ai._evaluate_dynamic_clearance(start, target, 0, [body], [])
				# Independent analytic moving-sphere closest approach. This uses
				# an enclosing sphere for the default drone, not Godot contact.
				var action_duration := maxf(1.0, ceilf(start.distance_to(target) / maxf(ai.navigator.effective_speed(), 0.001) / tick)) * tick
				var relative_start: Vector3 = start - body.global_position
				var relative_delta: Vector3 = (target - start) - tag.estimated_velocity * action_duration
				var fraction := clampf(-relative_start.dot(relative_delta) / relative_delta.length_squared(), 0.0, 1.0) if relative_delta.length_squared() > 0.0000001 else 0.0
				var independent_contact := (relative_start + relative_delta * fraction).length() <= 0.89 + sphere.radius
				actions.append({"safe": clearance.y >= 0.0, "margin": clearance.y, "forward": offset.x, "sphere_contact": independent_contact})
			file.store_line(JSON.stringify({"seed": int(seed_text), "kind": kind, "speed": tag.estimated_velocity.length(), "duration": duration, "obs": obs, "actions": actions}))
	file.close()
	scene.queue_free()
	print("Wrote controlled moving-obstacle probes to ", output)
	quit()




