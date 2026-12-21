extends RefCounted

# Closed boxes count as touching within this world-space tolerance.
const TOUCH_EPS := 0.00001
const VELOCITY_EPS_SQUARED := 0.000000000001
const VERSION := "adjacent_joint_boxes_v1"

static func predict(start: Vector3, targets: Array, distance_per_tick: float, ticks: int) -> Array:
	var points: Array = [start]
	var cursor := start
	var index := 0
	for _tick in range(ticks):
		if index < targets.size():
			var target: Vector3 = targets[index]
			cursor = cursor.move_toward(target, maxf(0.0, distance_per_tick))
			if cursor == target:
				index += 1
		points.append(cursor)
	return points

static func minimum_center_distance(a0: Vector3, a1: Vector3, b0: Vector3, b1: Vector3) -> float:
	var r := a0 - b0
	var v := (a1 - a0) - (b1 - b0)
	var u := 0.0
	if v.length_squared() > VELOCITY_EPS_SQUARED:
		u = clampf(-r.dot(v) / v.length_squared(), 0.0, 1.0)
	return (r + u * v).length()

# Centers include the shape's world offset. Half extents are world aligned.
static func swept_boxes(a0: Vector3, a1: Vector3, ah: Vector3, b0: Vector3, b1: Vector3, bh: Vector3) -> bool:
	var r := a0 - b0
	var v := (a1 - a0) - (b1 - b0)
	var extent := ah + bh + Vector3.ONE * TOUCH_EPS
	var enter := 0.0
	var leave := 1.0
	for axis in range(3):
		if absf(v[axis]) <= 0.000000000001:
			if absf(r[axis]) > extent[axis]:
				return false
		else:
			var first := (-extent[axis] - r[axis]) / v[axis]
			var last := (extent[axis] - r[axis]) / v[axis]
			enter = maxf(enter, minf(first, last))
			leave = minf(leave, maxf(first, last))
			if enter > leave:
				return false
	return true

static func pair_interval(a0: Vector3, a1: Vector3, b0: Vector3, b1: Vector3, shapes_a: Array, shapes_b: Array, same_end_voxel: bool) -> Dictionary:
	var distance := minimum_center_distance(a0, a1, b0, b1)
	var box_conflict := false
	for sa: Dictionary in shapes_a:
		for sb: Dictionary in shapes_b:
			if sa.kind == "body" and sb.kind == "body":
				continue
			if swept_boxes(a0 + sa.offset, a1 + sa.offset, sa.half, b0 + sb.offset, b1 + sb.offset, sb.half):
				box_conflict = true
	return {"conflict": same_end_voxel or distance < 0.65 or box_conflict,
		"same_cell": same_end_voxel, "center": distance < 0.65,
		"box": box_conflict, "minimum_distance": distance}
