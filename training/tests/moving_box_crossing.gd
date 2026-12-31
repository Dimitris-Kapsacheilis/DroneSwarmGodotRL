extends SceneTree
## Independent physics overlap check against the drone's collision shape.
const MovingBox = preload("res://scripts/maps/moving_box.gd")
const Drone = preload("res://scenes/drone.tscn")
const Grid = preload("res://scripts/grid_manager.gd")

var contacts := 0

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	var arena := Node3D.new()
	root.add_child(arena)
	var grid := Grid.new()
	grid.name = "GridManager"
	arena.add_child(grid)
	var drone = Drone.instantiate()
	drone.freeze = true
	drone.position = Vector3(8, 5, 5)
	arena.add_child(drone)
	var collider: CollisionShape3D = drone.get_node("CollisionShape3D")
	var sensor := Area3D.new()
	sensor.collision_layer = 0
	sensor.collision_mask = 2
	var shape := CollisionShape3D.new()
	shape.shape = collider.shape
	sensor.add_child(shape)
	arena.add_child(sensor)
	sensor.global_transform = collider.global_transform
	var body = MovingBox.new()
	body.setup(Vector3(8, 5, 5), Vector3.RIGHT, 3.0, 3.0, -PI * 0.5, Vector3.ONE)
	arena.add_child(body)
	sensor.body_entered.connect(func(hit: Node):
		if hit == body:
			contacts += 1
	)
	for tick in range(120):
		await physics_frame
	var crossing_contacts := contacts
	body.center.y = 9.0
	for tick in range(120):
		await physics_frame
	var failures := int(crossing_contacts == 0) + int(contacts != crossing_contacts)
	if failures:
		push_error("Unexpected crossing or offset contact count")
	arena.queue_free()
	print("Passed moving box physical crossing check: contacts=%d failures=%d" % [crossing_contacts, failures])
	quit(1 if failures else 0)
