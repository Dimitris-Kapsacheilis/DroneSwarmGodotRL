extends SceneTree
const Planner = preload("res://scripts/recovery_planner.gd")

func _initialize() -> void:
	var start := Vector3i.ZERO
	var goal := Vector3i(2, 0, 0)
	var known := {start: true, Vector3i(1, 0, 0): true, goal: true}
	var path := Planner.route(start, goal, known, Vector3i(3, 3, 3))
	assert(path == [start, Vector3i(1, 0, 0), goal])
	known.erase(Vector3i(1, 0, 0))
	assert(Planner.route(start, goal, known, Vector3i(3, 3, 3)).is_empty())
	known[Vector3i(0, 1, 0)] = true
	known[Vector3i(1, 1, 0)] = true
	known[Vector3i(2, 1, 0)] = true
	assert(Planner.route(start, goal, known, Vector3i(3, 3, 3)).size() == 5)
	assert(Planner.route(start, start, {}, Vector3i(3, 3, 3)) == [start])
	var partial := {start: true, Vector3i(1, 0, 0): true}
	assert(Planner.route(start, goal, partial, Vector3i(3, 3, 3)).is_empty())
	assert(Planner.approach(start, goal, partial, Vector3i(3, 3, 3)) == [start, Vector3i(1, 0, 0)])
	assert(Planner.approach(start, goal, {start: true}, Vector3i(3, 3, 3)).is_empty())
	print("Passed recovery planner checks")
	quit()
