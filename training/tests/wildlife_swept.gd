extends SceneTree

const Animal = preload("res://scripts/maps/wildlife.gd")
const DroneScene = preload("res://scenes/drone.tscn")
const Grid = preload("res://scripts/grid_manager.gd")

class CrossingBird extends "res://scripts/maps/wildlife.gd":
	var crossing_start := Vector3.ZERO
	var crossing_speed := 0.0
	func _path(t: float) -> Vector3:
		return crossing_start + Vector3.RIGHT * crossing_speed * t

var failures := 0
var contacts := 0

func check(condition: bool, message: String) -> void:
	if not condition:
		failures += 1
		push_error(message)

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var arena := Node3D.new()
	root.add_child(arena)
	var grid := Grid.new()
	grid.name = "GridManager"
	arena.add_child(grid)
	var bird := CrossingBird.new()
	bird.crossing_start = Vector3(5, 5, 5)
	bird.crossing_speed = 2.0
	bird.setup("bird", Vector3.ZERO, 0.0, Vector3(30, 30, 30))
	arena.add_child(bird)
	bird.set_physics_process(false)
	# A long, narrow intersection between the former nine sample points.
	check(bird.segment_surface_distance(Vector3(0, 5.05, 5), Vector3(80, 5.05, 5)) < 0.00001,
		"Segment through a body box must intersect")
	check(absf(bird.segment_surface_distance(Vector3(0, 7.25, 5), Vector3(80, 7.25, 5)) - 2.0) < 0.0001,
		"Segment clearance must match the nearest box face")
	var drone = DroneScene.instantiate()
	drone.freeze = true
	drone.position = Vector3(8, 5, 5)
	arena.add_child(drone)
	drone.collided.connect(func(body: Node):
		if body == bird:
			contacts += 1
	)
	# Let the moving bird pass through the stationary drone using physics ticks.
	bird.set_physics_process(true)
	for tick in range(120):
		await physics_frame
	check(contacts > 0, "A waiting drone must report a physical wildlife contact")
	# Repeat the same crossing above the drone with a clear separation.
	bird.crossing_start.y = 9.0
	bird.elapsed = 0.0
	bird.position = bird.crossing_start
	var contacts_before := contacts
	for tick in range(120):
		await physics_frame
	check(contacts == contacts_before, "An offset crossing must not report contact")
	arena.queue_free()
	print("Passed wildlife swept geometry and stationary crossing checks: contacts=%d failures=%d" % [contacts, failures])
	quit(1 if failures else 0)
