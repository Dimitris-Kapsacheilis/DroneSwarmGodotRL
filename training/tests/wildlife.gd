extends SceneTree

const Spawner = preload("res://scripts/ObstacleSpawner.gd")
const Animal = preload("res://scripts/maps/wildlife.gd")

func _initialize() -> void:
	call_deferred("run_checks")

func run_checks() -> void:
	var spawner = Spawner.new()
	spawner.training_map = "forest"
	spawner.forest_tree_count_min = 12
	spawner.forest_tree_count_max = 12
	spawner.moving_wildlife = true
	spawner.birds = 2
	spawner.squirrels = 2
	spawner.deer = 2
	root.add_child(spawner)
	var first: Array = []
	var animals: Array = []
	for body in spawner.placed_obstacles:
		if body.get_script() == Animal:
			animals.append(body)
			first.append(body.position)
	assert(animals.size() == 6, "Expected two animals of each species")
	for body in animals:
		var start: Vector3 = body.position
		body._physics_process(0.25)
		assert(body.position.distance_to(start) > 0.0001, "Animal should move")
		assert(body.velocity.length() > 0.0, "Velocity should be reported")
		for tick in range(100):
			body._physics_process(0.1)
			assert(body.position.x >= 0 and body.position.z >= 0)
			assert(body.position.x <= 30 and body.position.z <= 30)
	spawner.reset_forest_sequence(1)
	spawner.reset_obstacles()
	var second: Array = []
	for body in spawner.placed_obstacles:
		if body.get_script() == Animal:
			second.append(body.position)
	assert(first == second, "Seeded reset must reproduce wildlife")
	spawner.moving_wildlife = false
	spawner.reset_obstacles()
	for body in spawner.placed_obstacles:
		assert(body.get_script() != Animal)
	spawner.queue_free()
	print("Passed wildlife motion and seeded reset checks")
	quit()
