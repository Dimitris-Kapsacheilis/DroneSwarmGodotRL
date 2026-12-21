extends SceneTree

const G = preload("res://scripts/adjacent_joint_geometry.gd")

class GridStub extends Node:
	func world_to_grid(p: Vector3) -> Vector3i:
		return Vector3i(p.floor())

func _initialize() -> void:
	var half := Vector3(0.65, 0.25, 0.5)
	assert(G.swept_boxes(Vector3.ZERO, Vector3.RIGHT, half, Vector3.RIGHT, Vector3.ZERO, half))
	assert(not G.swept_boxes(Vector3.ZERO, Vector3.RIGHT, half, Vector3.UP, Vector3.UP + Vector3.RIGHT, half))
	assert(G.swept_boxes(Vector3.ZERO, Vector3.ZERO, half, Vector3.RIGHT, Vector3.RIGHT, half))
	assert(not G.swept_boxes(Vector3.ZERO, Vector3.ZERO, half, Vector3.RIGHT * 2, Vector3.RIGHT * 2, half))
	assert(not G.swept_boxes(Vector3.ZERO, Vector3(2, 0, 0), half, Vector3(0, 0, 3), Vector3(2, 0, 3), half))
	# Axis intervals overlap individually but never at a common time.
	assert(not G.swept_boxes(Vector3.ZERO, Vector3(4, 4, 0), half, Vector3(0, 4, 0), Vector3(0, 4, 0), half))
	assert(is_equal_approx(G.minimum_center_distance(Vector3.ZERO, Vector3.RIGHT, Vector3.RIGHT, Vector3.ZERO), 0.0))
	var path := G.predict(Vector3.ZERO, [Vector3.ONE], 100.0 / 60.0, 3)
	assert(path[1] != Vector3.ONE and path[2] == Vector3.ONE and path[3] == Vector3.ONE)
	assert(G.swept_boxes(Vector3.ZERO, Vector3(0, 1, 1), half, Vector3.UP, Vector3(0, 0, 1), half))
	assert(not G.swept_boxes(Vector3.ZERO, Vector3.RIGHT, half, Vector3(2, 0, 0), Vector3(3, 0, 0), half))
	assert(G.swept_boxes(Vector3.ZERO, Vector3.RIGHT, half, Vector3(2, 0, 0), Vector3(2, 0, 0), half))
	assert(G.swept_boxes(Vector3.ZERO, Vector3.ZERO, half, Vector3(1.3, 0, 0), Vector3(1.3, 0, 0), half))
	assert(not G.swept_boxes(Vector3.ZERO, Vector3.ZERO, half, Vector3(1.3001, 0, 0), Vector3(1.3001, 0, 0), half))
	var coordinator = preload("res://scripts/adjacent_joint_coordinator.gd").new()
	var grid := GridStub.new()
	var shapes := [[{"kind": "bumper", "offset": Vector3.ZERO, "half": half}]]
	var all_shapes := [shapes[0], shapes[0], shapes[0]]
	var a := [Vector3.ZERO, Vector3.RIGHT]
	var b := [Vector3(2, 0, 0), Vector3(3, 0, 0)]
	var c := [Vector3(0, 5, 0), Vector3(0, 5, 0)]
	assert(not coordinator.check_paths([a, b, c], all_shapes, grid).conflict)
	assert(coordinator.check_paths([a, [b[0], b[0]], c], all_shapes, grid).conflict)
	assert(coordinator.check_paths([a, [Vector3(2, 0, 0), Vector3.RIGHT], c], all_shapes, grid).conflict)
	coordinator.ages[0] = 2
	var records := [{"id": 0}, {"id": 1}, {"id": 2}]
	assert(coordinator.score_mask(1, [0, 1, 2], records, 3)[0] > coordinator.score_mask(6, [0, 1, 2], records, 3)[0])
	coordinator.reset_episode()
	assert(coordinator.ages.is_empty())
	grid.free()
	print("Passed joint geometry checks")
	quit()
