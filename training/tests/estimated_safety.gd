extends SceneTree

const Coordinator = preload("res://scripts/adjacent_joint_coordinator.gd")

class ModelStub extends RefCounted:
	var active := true
	var severity := 1.0
	var localization_age := {0: 2}
	func has_source(source: String) -> bool:
		return source == "localization"
	func estimated_position(_id: int, truth: Vector3) -> Vector3:
		return truth + Vector3.RIGHT

class DroneStub extends Node3D:
	var drone_id := 0
	var domain_model = ModelStub.new()

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var coordinator = Coordinator.new()
	var drone := DroneStub.new()
	root.add_child(drone)
	drone.position = Vector3(2, 2, 2)
	assert(coordinator.safety_position(drone, false) == drone.global_position)
	assert(coordinator.safety_position(drone, true) == drone.global_position + Vector3.RIGHT)
	assert(not coordinator.estimate_stale(drone))
	var shapes := [{"kind": "bumper", "offset": Vector3.ZERO, "half": Vector3.ONE}]
	var inflated: Array = coordinator.estimated_shapes(shapes, drone, true)
	assert(inflated[0].half.x > 1.0 and shapes[0].half == Vector3.ONE)
	drone.domain_model.severity = 1.5
	assert(coordinator.estimated_shapes(shapes, drone, true)[0].half.x > inflated[0].half.x)
	drone.domain_model.localization_age[0] = 4
	assert(coordinator.estimate_stale(drone))
	drone.free()
	print("Passed estimated safety checks")
	quit()

