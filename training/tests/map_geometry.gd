extends SceneTree

const Geometry = preload("res://scripts/map_geometry_diagnostics.gd")
class TestGrid extends RefCounted:
	var grid_size := Vector3i(3, 3, 3)
	var cell_size := 2.0
	func is_cell_strictly_free(c: Vector3i) -> bool:
		return c.x >= 0 and c.x < 3 and c.y >= 0 and c.y < 3 and c.z >= 0 and c.z < 3 and c.x != 1
	func world_to_grid(p: Vector3) -> Vector3i:
		return Vector3i((p / cell_size).floor())

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var a := Node3D.new()
	root.add_child(a)
	a.position = Vector3.ONE
	var result: Dictionary = Geometry.measure(TestGrid.new(), [a])
	var ok: bool = result.free_cells == 18 and result.reachable_cells == 9 and result.reachable_volume == 72.0 and result.valid_actual_starts == 1 and result.centerline_min_width == 0.0
	a.free()
	if not ok:
		push_error("Unexpected geometry: %s" % result)
	else:
		print("Passed map geometry checks")
	quit(0 if ok else 1)
