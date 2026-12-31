extends SceneTree

const Controller = preload("res://scripts/ai_controller_3d.gd")
const Tag = preload("res://scripts/ObstacleTag.gd")

class NavigatorStub extends Node3D:
	func effective_speed() -> float:
		return 10.0

class ShapeStub extends Node3D:
	var surface_distance := 0.125
	func segment_surface_distance(_start: Vector3, _end: Vector3) -> float:
		return surface_distance

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var controller = Controller.new()
	var drone := Node3D.new()
	var nav := NavigatorStub.new()
	var body := Node3D.new()
	var shape := ShapeStub.new()
	for node in [drone, nav, body, shape]:
		root.add_child(node)
	controller.drone = drone
	controller.navigator = nav
	body.position = Vector3(5, 0, 0)
	var tag = Tag.new()
	tag.name = "ObstacleTag"
	tag.bounding_radius = 2.0
	body.add_child(tag)
	var clearance: Vector2 = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3(10, 0, 0), 0, [body], [])
	assert(clearance.x == 0.0 and clearance.y < 0.0)
	clearance = controller._evaluate_dynamic_clearance(Vector3(0, 4, 0), Vector3(10, 4, 0), 0, [body], [])
	assert(absf(clearance.x - 2.0) < 0.001 and clearance.y > 0.0)
	# A moving sphere crosses the route between its endpoints.
	body.position = Vector3(5, 5, 0)
	tag.estimated_velocity = Vector3(0, -10, 0)
	clearance = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3(10, 0, 0), 0, [body], [])
	assert(clearance.x < 0.001 and clearance.y < 0.0)
	# A mover can also enter a stationary drone's position during one tick.
	body.position = Vector3(5, 0, 0)
	tag.estimated_velocity = Vector3(-600, 0, 0)
	clearance = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3.ZERO, 0, [body], [])
	assert(clearance.x < 0.001 and clearance.y < 0.0)
	# Explicit decision-duration forecasts distinguish an incoming hold from
	# a crossing that occurs after the hold interval.
	body.position = Vector3(3, 0, 0)
	tag.bounding_radius = 0.25
	tag.estimated_velocity = Vector3(-2, 0, 0)
	clearance = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3.ZERO, 0, [body], [], 0.25)
	assert(clearance.y > 0.0)
	clearance = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3.ZERO, 0, [body], [], 1.5)
	assert(clearance.y < 0.0)
	# A rotating shape must use its enclosing sphere, even if its present
	# oriented surface is far from the route.
	tag.bounding_radius = 2.0
	tag.estimated_velocity = Vector3.ZERO
	tag.angular_speed = 2.0
	# Attach the rotating tag to the shape stub for the forecast.
	body.remove_child(tag)
	shape.add_child(tag)
	shape.position = Vector3(5, 2.1, 0)
	shape.surface_distance = 20.0
	clearance = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3(10, 0, 0), 0, [shape], [], 1.0)
	assert(clearance.y < 0.0)
	# Accelerating hazards expand the linear forecast conservatively.
	tag.angular_speed = 0.0
	tag.estimated_acceleration = Vector3(0, 4, 0)
	shape.surface_distance = 1.5
	clearance = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3(10, 0, 0), 0, [shape], [], 1.0)
	assert(clearance.y < 0.0)
	tag.estimated_acceleration = Vector3.ZERO
	shape.remove_child(tag)
	body.add_child(tag)
	shape.surface_distance = 0.125
	# Continuous estimated checks catch crossings between sample points.
	controller.mpc_prediction_seconds = 1.0
	controller.mpc_prediction_horizon = 1
	var estimated_margin: float = controller._estimated_directional_clearance(Vector3.ZERO, Vector3.ZERO,
		[{"pos": Vector3(2, 0, 0), "vel": Vector3(-8, 0, 0)}], {})
	assert(estimated_margin < 0.0)
	# Even an aggressively small configured margin must enclose the drone.
	tag.estimated_velocity = Vector3.ZERO
	body.position = Vector3(5, 0.9, 0)
	tag.bounding_radius = 0.1
	controller.mpc_base_clearance = 0.01
	controller.mpc_max_clearance = 0.02
	clearance = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3(10, 0, 0), 0, [body], [])
	assert(clearance.y < 0.0)
	clearance = controller._evaluate_dynamic_clearance(Vector3.ZERO, Vector3.ONE, 0, [shape], [])
	assert(absf(clearance.x - 0.125) < 0.001 and clearance.y < 0.0)
	controller.free()
	for node in [drone, nav, body, shape]:
		node.queue_free()
	print("Passed generic moving clearance checks")
	quit()
