extends SceneTree

const MovingBox = preload("res://scripts/maps/moving_box.gd")
var failures := 0

func check(condition: bool, message: String) -> void:
	if not condition:
		failures += 1
		push_error(message)

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	var scene = load("res://scenes/swarm_test.tscn").instantiate()
	scene.get_node("Obstacles").training_map = "forest"
	scene.get_node("NoFlyZoneManager").num_zones = 0
	root.add_child(scene)
	var spawner = scene.get_node("Obstacles")
	spawner.moving_encounters = "crossing"
	spawner.reset_forest_sequence(98765)
	var swarm = scene.get_node("Swarm Controller")
	swarm.reset_environment()
	check(swarm.encounter_targeted_starts > 0, "Crossing mode must target at least one valid drone start")
	var first := []
	var boxes := []
	for body in spawner.placed_obstacles:
		if body.get_script() == MovingBox:
			first.append(body.position)
			boxes.append(body)
	check(boxes.size() > 0, "Crossing mode must place a moving box on the forest fixture")
	for body in boxes:
		var old: Vector3 = body.position
		var elapsed: float = body.elapsed
		body._physics_process(0.1)
		check(body.position.distance_to(old) > 0.00001, "Box must move")
		check(absf(body.velocity.length() - absf(body.amplitude * body.angular_speed * cos(body.phase + (elapsed + 0.1) * body.angular_speed))) < 0.0001, "Published velocity must match the path derivative")
		check(body.get_node("CollisionShape3D").shape is BoxShape3D, "Box must have a physical collider")
		check(scene.get_node("GridManager").dynamic_obstacle_cells.size() > 0, "Moving boxes must update occupancy")
	spawner.reset_forest_sequence(98765)
	spawner.reset_obstacles()
	var second := []
	for body in spawner.placed_obstacles:
		if body.get_script() == MovingBox:
			second.append(body.position)
	check(first == second, "Seeded encounter reset must reproduce initial poses")
	spawner.reset_obstacles()
	var third := []
	for body in spawner.placed_obstacles:
		if body.get_script() == MovingBox:
			third.append(body.position)
	check(second != third, "Successive episodes must vary encounters")
	spawner.moving_encounters = "off"
	spawner.reset_obstacles()
	for body in spawner.placed_obstacles:
		check(body.get_script() != MovingBox, "Off mode must remove boxes")
	scene.queue_free()
	print("Passed moving encounter placement and motion checks: boxes=%d failures=%d" % [first.size(), failures])
	quit(1 if failures else 0)
