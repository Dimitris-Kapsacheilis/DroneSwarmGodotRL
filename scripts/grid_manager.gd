
class_name GridManager
extends Node3D

@export_group("Grid Dimensions")
@export var grid_size: Vector3i = Vector3i(30, 30, 30)
@export var cell_size: float = 1.0
@export var sensor_radius: float = 3.0
@export var octree_step_size: int = 3

@export_group("Boundary Visualization")
@export var show_boundary_lines: bool = true
@export var boundary_color: Color = Color(0.2, 0.8, 1.0, 0.8)
@export var boundary_line_width: float = 2.0

@export_group("Trail Transparency & Buildup")
@export_range(0.005, 0.15, 0.005) var initial_trail_alpha: float = 0.01
@export_range(0.001, 0.1, 0.001) var trail_buildup_speed: float = 0.005
@export_range(0.3, 1.0, 0.05) var max_trail_alpha: float = 1.0
@export_range(0.1, 1.0, 0.05) var trail_scale: float = 0.90

# ============================================================
# GLOBAL GRID STATE
# ============================================================

var visited_cells: Dictionary = {}
var obstacle_cells: Dictionary = {}
var blocked_cells: Dictionary = {}

# Per-drone tracking.
var drone_visited: Dictionary = {}
var drone_last_center: Dictionary = {}
var drone_colors: Dictionary = {}
var drone_multimeshes: Dictionary = {}
var drone_visibility: Dictionary = {}
var drone_mesh_dirty: Dictionary = {}

# Tracks which cells belong to each registered obstacle.
# This allows complete obstacle removal.
var obstacle_registry: Dictionary = {}

var total_traversable_cells: int = 0
var _total_grid_volume: int = 0

var _boundary_mesh_instance: MeshInstance3D = null


# ============================================================
# INITIALIZATION
# ============================================================

func _ready() -> void:
	cell_size = maxf(cell_size, 0.001)
	octree_step_size = maxi(octree_step_size, 1)

	_total_grid_volume = (
		grid_size.x * grid_size.y * grid_size.z
	)

	total_traversable_cells = _total_grid_volume

	_create_boundary_lines()
	reset_grid()


func _physics_process(_delta: float) -> void:
	var drones := get_tree().get_nodes_in_group("drones")

	for drone_node in drones:
		if (
			not is_instance_valid(drone_node)
			or drone_node.is_queued_for_deletion()
			or not drone_node is Node3D
		):
			continue

		var drone_3d := drone_node as Node3D

		var d_id: int = (
			int(drone_node.get("drone_id"))
			if _has_property(drone_node, "drone_id")
			else drone_node.get_instance_id()
		)

		var d_col: Color = (
			drone_node.get("drone_color")
			if _has_property(drone_node, "drone_color")
			else Color.WHITE
		)

		_ensure_drone_registered(d_id, d_col)
		_mark_drone_visited_around(d_id, drone_3d.global_position)

	for d_id in drone_mesh_dirty.keys():
		if not drone_mesh_dirty.get(d_id, false):
			continue

		if not drone_visibility.get(d_id, true):
			continue

		_refresh_drone_trail_mesh(d_id)
		drone_mesh_dirty[d_id] = false


func _has_property(object: Object, property_name: String) -> bool:
	if not is_instance_valid(object):
		return false

	for property in object.get_property_list():
		if property.name == property_name:
			return true

	return false


# ============================================================
# PER-DRONE TRAIL VISUALIZATION
# ============================================================

func _ensure_drone_registered(
	d_id: int,
	d_color: Color
) -> void:
	if drone_visited.has(d_id):
		return

	drone_visited[d_id] = {}
	drone_last_center[d_id] = Vector3i(-9999, -9999, -9999)
	drone_colors[d_id] = d_color
	drone_visibility[d_id] = true
	drone_mesh_dirty[d_id] = false

	_create_drone_multimesh(d_id)


func _create_drone_multimesh(d_id: int) -> void:
	if DisplayServer.get_name() == "headless":
		return

	if (
		drone_multimeshes.has(d_id)
		and is_instance_valid(drone_multimeshes[d_id])
	):
		drone_multimeshes[d_id].queue_free()

	var mmi := MultiMeshInstance3D.new()
	mmi.name = "TrailMesh_Drone_%d" % d_id

	add_child(mmi)

	var mm := MultiMesh.new()
	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.use_colors = true

	var scale_offset := (
		1.0 - float(abs(d_id) % 5) * 0.02
	)

	var box_mesh := BoxMesh.new()
	box_mesh.size = Vector3.ONE * (
		cell_size * trail_scale * scale_offset
	)

	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.blend_mode = BaseMaterial3D.BLEND_MODE_MIX
	mat.no_depth_test = false

	box_mesh.material = mat
	mm.mesh = box_mesh

	mmi.multimesh = mm
	mmi.visible = drone_visibility.get(d_id, true)

	drone_multimeshes[d_id] = mmi


func _refresh_drone_trail_mesh(d_id: int) -> void:
	if DisplayServer.get_name() == "headless":
		return

	if not drone_multimeshes.has(d_id):
		return

	if not drone_visited.has(d_id):
		return

	var mmi: MultiMeshInstance3D = drone_multimeshes[d_id]

	if not is_instance_valid(mmi) or mmi.multimesh == null:
		return

	var cells_dict: Dictionary = drone_visited[d_id]
	var mm: MultiMesh = mmi.multimesh

	var count: int = cells_dict.size()

	mm.instance_count = count

	var base_col: Color = drone_colors.get(
		d_id,
		Color.WHITE
	)

	var idx: int = 0

	for coord in cells_dict:
		var visits: int = int(cells_dict[coord])

		var alpha := clampf(
			initial_trail_alpha
			+ float(visits - 1) * trail_buildup_speed,
			initial_trail_alpha,
			max_trail_alpha
		)

		var final_col := Color(
			base_col.r,
			base_col.g,
			base_col.b,
			alpha
		)

		var cell_world_pos := grid_to_world(coord)

		mm.set_instance_transform(
			idx,
			Transform3D(Basis(), cell_world_pos)
		)

		mm.set_instance_color(idx, final_col)

		idx += 1


func set_drone_trail_visible(
	d_id: int,
	is_visible: bool
) -> void:
	drone_visibility[d_id] = is_visible

	if (
		drone_multimeshes.has(d_id)
		and is_instance_valid(drone_multimeshes[d_id])
	):
		drone_multimeshes[d_id].visible = is_visible

		if is_visible and drone_mesh_dirty.get(d_id, false):
			_refresh_drone_trail_mesh(d_id)
			drone_mesh_dirty[d_id] = false


func set_all_trails_visible(is_visible: bool) -> void:
	for d_id in drone_multimeshes.keys():
		drone_visibility[d_id] = is_visible

		var mmi: MultiMeshInstance3D = drone_multimeshes[d_id]

		if not is_instance_valid(mmi):
			continue

		mmi.visible = is_visible

		if is_visible and drone_mesh_dirty.get(d_id, false):
			_refresh_drone_trail_mesh(d_id)
			drone_mesh_dirty[d_id] = false


# ============================================================
# COVERAGE & VISITATION
# ============================================================

func _mark_drone_visited_around(
	d_id: int,
	world_pos: Vector3
) -> void:
	var center_coord := world_to_grid(world_pos)

	if drone_last_center.get(
		d_id,
		Vector3i(-9999, -9999, -9999)
	) == center_coord:
		return

	drone_last_center[d_id] = center_coord

	var radius_in_cells := int(ceil(sensor_radius / cell_size))
	var changed := false

	var drone_cells: Dictionary = drone_visited[d_id]

	for dx in range(-radius_in_cells, radius_in_cells + 1):
		for dy in range(-radius_in_cells, radius_in_cells + 1):
			for dz in range(-radius_in_cells, radius_in_cells + 1):

				var coord := center_coord + Vector3i(dx, dy, dz)

				if not is_within_bounds(coord):
					continue

				var cell_world := grid_to_world(coord)

				if (
					world_pos.distance_squared_to(cell_world)
					> sensor_radius * sensor_radius
				):
					continue

				if not is_cell_strictly_free(coord):
					continue

				visited_cells[coord] = true

				var old_visits: int = int(
					drone_cells.get(coord, 0)
				)

				drone_cells[coord] = old_visits + 1

				changed = true

	if changed:
		drone_mesh_dirty[d_id] = true


func get_coverage_percentage() -> float:
	if total_traversable_cells <= 0:
		return 0.0

	return (
		float(visited_cells.size())
		/ float(total_traversable_cells)
	) * 100.0


func reset_grid() -> void:
	visited_cells.clear()
	obstacle_cells.clear()
	blocked_cells.clear()
	obstacle_registry.clear()

	for d_id in drone_visited.keys():
		drone_visited[d_id].clear()

		drone_last_center[d_id] = Vector3i(
			-9999,
			-9999,
			-9999
		)

		drone_mesh_dirty[d_id] = true

		if (
			drone_multimeshes.has(d_id)
			and is_instance_valid(drone_multimeshes[d_id])
		):
			var mm: MultiMesh = drone_multimeshes[d_id].multimesh

			if mm != null:
				mm.instance_count = 0

	var root := get_tree().current_scene if get_tree() else null

	if is_instance_valid(root):
		var nfz_manager := root.get_node_or_null(
			"NoFlyZoneManager"
		)

		if (
			is_instance_valid(nfz_manager)
			and nfz_manager.has_method("populate_blocked_cells")
		):
			nfz_manager.populate_blocked_cells(self)

	_update_total_traversable_count()


func _update_total_traversable_count() -> void:
	var blocked_count := 0

	for coord in obstacle_cells:
		if not blocked_cells.has(coord):
			blocked_count += 1

	for coord in blocked_cells:
		if not obstacle_cells.has(coord):
			blocked_count += 1

	total_traversable_cells = maxi(
		1,
		_total_grid_volume - blocked_count
	)


# ============================================================
# BLOCKED CELL MANAGEMENT
# ============================================================

func register_blocked_cell(coord: Vector3i) -> void:
	if not is_within_bounds(coord):
		return

	blocked_cells[coord] = true
	visited_cells.erase(coord)

	for d_id in drone_visited:
		drone_visited[d_id].erase(coord)
		drone_mesh_dirty[d_id] = true

	_update_total_traversable_count()


func unregister_blocked_cell(coord: Vector3i) -> void:
	blocked_cells.erase(coord)
	_update_total_traversable_count()


# ============================================================
# OBSTACLE REGISTRATION
# ============================================================

func register_obstacle(target) -> void:
	if target == null:
		return

	if target is Array:
		for item in target:
			register_obstacle(item)
		return

	var key: int = -1
	var cells: Dictionary = {}

	if target is Node3D:
		key = target.get_instance_id()

		var pos: Vector3 = target.global_position

		if _has_property(target, "radius"):
			cells = _get_sphere_obstacle_cells(
				pos,
				float(target.get("radius"))
			)

		elif _has_property(target, "size"):
			var size_value = target.get("size")

			if size_value is Vector3:
				cells = _get_box_obstacle_cells(
					pos,
					size_value
				)
			else:
				cells = _get_single_obstacle_cell(
					world_to_grid(pos)
				)

		elif target.has_node("CollisionShape3D"):
			var col_shape := target.get_node(
				"CollisionShape3D"
			) as CollisionShape3D

			if is_instance_valid(col_shape) and col_shape.shape is BoxShape3D:
				cells = _get_box_obstacle_cells(
					pos,
					col_shape.shape.size
				)

			elif is_instance_valid(col_shape) and col_shape.shape is SphereShape3D:
				cells = _get_sphere_obstacle_cells(
					pos,
					col_shape.shape.radius
				)

			else:
				cells = _get_single_obstacle_cell(
					world_to_grid(pos)
				)

		else:
			cells = _get_single_obstacle_cell(
				world_to_grid(pos)
			)

	elif target is Vector3:
		cells = _get_single_obstacle_cell(
			world_to_grid(target)
		)

	elif target is Vector3i:
		cells = _get_single_obstacle_cell(target)

	else:
		return

	if key != -1:
		if obstacle_registry.has(key):
			_remove_obstacle_cells(obstacle_registry[key])

		obstacle_registry[key] = cells.keys()

	_apply_obstacle_cells(cells)
	_update_total_traversable_count()


func unregister_obstacle(target) -> void:
	if target == null:
		return

	var cells_to_remove: Array = []

	if target is Node3D:
		var key: int = target.get_instance_id()

		if obstacle_registry.has(key):
			cells_to_remove = obstacle_registry[key]
			obstacle_registry.erase(key)
		else:
			cells_to_remove = [
				world_to_grid(target.global_position)
			]

	elif target is Vector3:
		cells_to_remove = [
			world_to_grid(target)
		]

	elif target is Vector3i:
		cells_to_remove = [target]

	else:
		return

	_remove_obstacle_cells(cells_to_remove)
	_update_total_traversable_count()


func _get_single_obstacle_cell(
	coord: Vector3i
) -> Dictionary:
	var result: Dictionary = {}

	if is_within_bounds(coord):
		result[coord] = true

	return result


func _get_sphere_obstacle_cells(
	world_pos: Vector3,
	radius: float
) -> Dictionary:
	var result: Dictionary = {}

	var center := world_to_grid(world_pos)
	var r_cells := int(ceil(maxf(radius, 0.0) / cell_size))

	for dx in range(-r_cells, r_cells + 1):
		for dy in range(-r_cells, r_cells + 1):
			for dz in range(-r_cells, r_cells + 1):

				var coord := center + Vector3i(dx, dy, dz)

				if not is_within_bounds(coord):
					continue

				var cell_pos := grid_to_world(coord)

				if (
					world_pos.distance_squared_to(cell_pos)
					<= radius * radius
				):
					result[coord] = true

	return result


func _get_box_obstacle_cells(
	world_pos: Vector3,
	box_size: Vector3
) -> Dictionary:
	var result: Dictionary = {}

	var half := box_size * 0.5

	var min_coord := world_to_grid(world_pos - half)
	var max_coord := world_to_grid(world_pos + half)

	for x in range(min_coord.x, max_coord.x + 1):
		for y in range(min_coord.y, max_coord.y + 1):
			for z in range(min_coord.z, max_coord.z + 1):

				var coord := Vector3i(x, y, z)

				if is_within_bounds(coord):
					result[coord] = true

	return result


func _apply_obstacle_cells(cells: Dictionary) -> void:
	for coord in cells:
		obstacle_cells[coord] = true
		visited_cells.erase(coord)

		for d_id in drone_visited:
			drone_visited[d_id].erase(coord)
			drone_mesh_dirty[d_id] = true


func _remove_obstacle_cells(cells: Array) -> void:
	for coord in cells:
		obstacle_cells.erase(coord)


func _mark_single_cell_obstacle(coord: Vector3i) -> void:
	var cells := _get_single_obstacle_cell(coord)
	_apply_obstacle_cells(cells)


func _register_sphere_obstacle(
	world_pos: Vector3,
	radius: float
) -> void:
	_apply_obstacle_cells(
		_get_sphere_obstacle_cells(world_pos, radius)
	)


func _register_box_obstacle(
	world_pos: Vector3,
	box_size: Vector3
) -> void:
	_apply_obstacle_cells(
		_get_box_obstacle_cells(world_pos, box_size)
	)


func is_cell_strictly_free(coord: Vector3i) -> bool:
	if not is_within_bounds(coord):
		return false

	return (
		not obstacle_cells.has(coord)
		and not blocked_cells.has(coord)
	)


# ============================================================
# PATH & STEP SAFETY
# ============================================================

func is_straight_path_safe(
	from_coord: Vector3i,
	to_coord: Vector3i
) -> bool:
	if not is_within_bounds(from_coord):
		return false

	if not is_within_bounds(to_coord):
		return false

	return not is_straight_path_hazardous(
		from_coord,
		to_coord
	)


func is_straight_path_hazardous(
	from_coord: Vector3i,
	to_coord: Vector3i
) -> bool:
	var steps := maxi(
		abs(to_coord.x - from_coord.x),
		maxi(
			abs(to_coord.y - from_coord.y),
			abs(to_coord.z - from_coord.z)
		)
	)

	if steps == 0:
		return not is_cell_strictly_free(from_coord)

	for s in range(steps + 1):
		var t := float(s) / float(steps)

		var check_coord := Vector3i(
			roundi(lerpf(float(from_coord.x), float(to_coord.x), t)),
			roundi(lerpf(float(from_coord.y), float(to_coord.y), t)),
			roundi(lerpf(float(from_coord.z), float(to_coord.z), t))
		)

		if not is_cell_strictly_free(check_coord):
			return true

	return false


func get_adjacent_octree_center(
	current_coord: Vector3i,
	direction_idx: int
) -> Vector3i:
	const DIRS: Array[Vector3i] = [
		Vector3i(1, 0, 0),
		Vector3i(-1, 0, 0),
		Vector3i(0, 1, 0),
		Vector3i(0, -1, 0),
		Vector3i(0, 0, 1),
		Vector3i(0, 0, -1),
		Vector3i(0, 0, 0)
	]

	if direction_idx < 0 or direction_idx >= DIRS.size():
		return current_coord

	if direction_idx == 6:
		return current_coord

	var target := (
		current_coord
		+ DIRS[direction_idx] * octree_step_size
	)

	target.x = clampi(target.x, 0, grid_size.x - 1)
	target.y = clampi(target.y, 0, grid_size.y - 1)
	target.z = clampi(target.z, 0, grid_size.z - 1)

	return target


# ============================================================
# FRONTIER DETECTION
# ============================================================

func get_frontier_centroids(
	max_count: int
) -> Array[Vector3]:
	var frontiers: Array[Vector3] = []

	if visited_cells.is_empty() or max_count <= 0:
		return frontiers

	var step := 4

	for x in range(0, grid_size.x, step):
		for y in range(0, grid_size.y, step):
			for z in range(0, grid_size.z, step):

				var coord := Vector3i(x, y, z)

				if visited_cells.has(coord):
					continue

				if not is_cell_strictly_free(coord):
					continue

				if _has_visited_neighbor(coord):
					frontiers.append(grid_to_world(coord))

					if frontiers.size() >= max_count:
						return frontiers

	return frontiers


func _has_visited_neighbor(coord: Vector3i) -> bool:
	const NEIGHBORS: Array[Vector3i] = [
		Vector3i(1, 0, 0),
		Vector3i(-1, 0, 0),
		Vector3i(0, 1, 0),
		Vector3i(0, -1, 0),
		Vector3i(0, 0, 1),
		Vector3i(0, 0, -1)
	]

	for neighbor in NEIGHBORS:
		if visited_cells.has(coord + neighbor):
			return true

	return false


# ============================================================
# PATHFINDING (3D A*)
# ============================================================

func find_path(
	start_input,
	target_input
) -> Array[Vector3]:
	var start_coord: Vector3i
	var target_coord: Vector3i

	if start_input is Vector3:
		start_coord = world_to_grid(start_input)
	elif start_input is Vector3i:
		start_coord = start_input
	else:
		return []

	if target_input is Vector3:
		target_coord = world_to_grid(target_input)
	elif target_input is Vector3i:
		target_coord = target_input
	else:
		return []

	var path: Array[Vector3] = []

	if not is_within_bounds(start_coord):
		return path

	if not is_within_bounds(target_coord):
		return path

	if not is_cell_strictly_free(start_coord):
		return path

	if not is_cell_strictly_free(target_coord):
		target_coord = _find_nearest_free_neighbor(target_coord)

		if target_coord == Vector3i(-1, -1, -1):
			return path

	if start_coord == target_coord:
		path.append(grid_to_world(target_coord))
		return path

	var open_set: Array[Vector3i] = [start_coord]

	var came_from: Dictionary = {}

	var g_score: Dictionary = {
		start_coord: 0.0
	}

	var f_score: Dictionary = {
		start_coord: _heuristic(start_coord, target_coord)
	}

	const NEIGHBORS: Array[Vector3i] = [
		Vector3i(1, 0, 0),
		Vector3i(-1, 0, 0),
		Vector3i(0, 1, 0),
		Vector3i(0, -1, 0),
		Vector3i(0, 0, 1),
		Vector3i(0, 0, -1),

		Vector3i(1, 1, 0),
		Vector3i(-1, 1, 0),
		Vector3i(1, -1, 0),
		Vector3i(-1, -1, 0),

		Vector3i(1, 0, 1),
		Vector3i(-1, 0, 1),
		Vector3i(1, 0, -1),
		Vector3i(-1, 0, -1),

		Vector3i(0, 1, 1),
		Vector3i(0, -1, 1),
		Vector3i(0, 1, -1),
		Vector3i(0, -1, -1)
	]

	var max_iterations := 2500
	var iterations := 0

	while not open_set.is_empty() and iterations < max_iterations:
		iterations += 1

		var current: Vector3i = open_set[0]
		var lowest_f: float = float(f_score.get(current, INF))
		var current_idx := 0

		for i in range(1, open_set.size()):
			var node: Vector3i = open_set[i]
			var f: float = float(f_score.get(node, INF))

			if f < lowest_f:
				lowest_f = f
				current = node
				current_idx = i

		if current == target_coord:
			return _reconstruct_path(came_from, current)

		open_set.remove_at(current_idx)

		for offset in NEIGHBORS:
			var neighbor := current + offset

			if not is_cell_strictly_free(neighbor):
				continue

			# Prevent diagonal corner cutting.
			if not _is_diagonal_step_safe(current, neighbor):
				continue

			var move_cost := sqrt(
				float(
					offset.x * offset.x
					+ offset.y * offset.y
					+ offset.z * offset.z
				)
			)

			var tentative_g := (
				float(g_score.get(current, INF))
				+ move_cost
			)

			if tentative_g < float(g_score.get(neighbor, INF)):
				came_from[neighbor] = current
				g_score[neighbor] = tentative_g

				f_score[neighbor] = (
					tentative_g
					+ _heuristic(neighbor, target_coord)
				)

				if not open_set.has(neighbor):
					open_set.append(neighbor)

	# No path found: return empty, never an unsafe target-only path.
	return path


func _is_diagonal_step_safe(
	from_coord: Vector3i,
	to_coord: Vector3i
) -> bool:
	var difference := to_coord - from_coord

	var changed_axes := 0

	if difference.x != 0:
		changed_axes += 1

	if difference.y != 0:
		changed_axes += 1

	if difference.z != 0:
		changed_axes += 1

	if changed_axes <= 1:
		return true

	# Check intermediate cells for diagonal movement.
	if difference.x != 0 and difference.y != 0:
		if not is_cell_strictly_free(
			from_coord + Vector3i(difference.x, 0, 0)
		):
			return false

		if not is_cell_strictly_free(
			from_coord + Vector3i(0, difference.y, 0)
		):
			return false

	if difference.x != 0 and difference.z != 0:
		if not is_cell_strictly_free(
			from_coord + Vector3i(difference.x, 0, 0)
		):
			return false

		if not is_cell_strictly_free(
			from_coord + Vector3i(0, 0, difference.z)
		):
			return false

	if difference.y != 0 and difference.z != 0:
		if not is_cell_strictly_free(
			from_coord + Vector3i(0, difference.y, 0)
		):
			return false

		if not is_cell_strictly_free(
			from_coord + Vector3i(0, 0, difference.z)
		):
			return false

	if changed_axes == 3:
		var checks: Array[Vector3i] = [
			from_coord + Vector3i(difference.x, 0, 0),
			from_coord + Vector3i(0, difference.y, 0),
			from_coord + Vector3i(0, 0, difference.z),

			from_coord + Vector3i(difference.x, difference.y, 0),
			from_coord + Vector3i(difference.x, 0, difference.z),
			from_coord + Vector3i(0, difference.y, difference.z)
		]

		for coord in checks:
			if not is_cell_strictly_free(coord):
				return false

	return true


func _heuristic(
	a: Vector3i,
	b: Vector3i
) -> float:
	return Vector3(
		float(a.x - b.x),
		float(a.y - b.y),
		float(a.z - b.z)
	).length()


func _reconstruct_path(
	came_from: Dictionary,
	current: Vector3i
) -> Array[Vector3]:
	var total_path: Array[Vector3] = [
		grid_to_world(current)
	]

	while came_from.has(current):
		current = came_from[current]
		total_path.append(grid_to_world(current))

	total_path.reverse()

	return total_path


func _find_nearest_free_neighbor(
	coord: Vector3i
) -> Vector3i:
	const DIRS: Array[Vector3i] = [
		Vector3i(1, 0, 0),
		Vector3i(-1, 0, 0),
		Vector3i(0, 1, 0),
		Vector3i(0, -1, 0),
		Vector3i(0, 0, 1),
		Vector3i(0, 0, -1)
	]

	for direction in DIRS:
		var neighbor := coord + direction

		if is_cell_strictly_free(neighbor):
			return neighbor

	return Vector3i(-1, -1, -1)


# ============================================================
# BOUNDARY LINE RENDERING
# ============================================================

func _create_boundary_lines() -> void:
	if not show_boundary_lines:
		return

	if DisplayServer.get_name() == "headless":
		return

	if is_instance_valid(_boundary_mesh_instance):
		_boundary_mesh_instance.queue_free()

	_boundary_mesh_instance = MeshInstance3D.new()
	_boundary_mesh_instance.name = "GridBoundaryVisual"

	add_child(_boundary_mesh_instance)

	_boundary_mesh_instance.global_position = global_position

	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.albedo_color = boundary_color
	mat.no_depth_test = true
	mat.render_priority = 2

	var imm_mesh := ImmediateMesh.new()
	imm_mesh.surface_begin(Mesh.PRIMITIVE_LINES)

	var w := float(grid_size.x) * cell_size
	var h := float(grid_size.y) * cell_size
	var d := float(grid_size.z) * cell_size

	var v0 := Vector3(0, 0, 0)
	var v1 := Vector3(w, 0, 0)
	var v2 := Vector3(w, 0, d)
	var v3 := Vector3(0, 0, d)

	var v4 := Vector3(0, h, 0)
	var v5 := Vector3(w, h, 0)
	var v6 := Vector3(w, h, d)
	var v7 := Vector3(0, h, d)

	imm_mesh.surface_add_vertex(v0)
	imm_mesh.surface_add_vertex(v1)

	imm_mesh.surface_add_vertex(v1)
	imm_mesh.surface_add_vertex(v2)

	imm_mesh.surface_add_vertex(v2)
	imm_mesh.surface_add_vertex(v3)

	imm_mesh.surface_add_vertex(v3)
	imm_mesh.surface_add_vertex(v0)

	imm_mesh.surface_add_vertex(v4)
	imm_mesh.surface_add_vertex(v5)

	imm_mesh.surface_add_vertex(v5)
	imm_mesh.surface_add_vertex(v6)

	imm_mesh.surface_add_vertex(v6)
	imm_mesh.surface_add_vertex(v7)

	imm_mesh.surface_add_vertex(v7)
	imm_mesh.surface_add_vertex(v4)

	imm_mesh.surface_add_vertex(v0)
	imm_mesh.surface_add_vertex(v4)

	imm_mesh.surface_add_vertex(v1)
	imm_mesh.surface_add_vertex(v5)

	imm_mesh.surface_add_vertex(v2)
	imm_mesh.surface_add_vertex(v6)

	imm_mesh.surface_add_vertex(v3)
	imm_mesh.surface_add_vertex(v7)

	imm_mesh.surface_end()

	_boundary_mesh_instance.mesh = imm_mesh
	_boundary_mesh_instance.material_override = mat


# ============================================================
# COORDINATE CONVERSIONS
# ============================================================

func world_to_grid(world_pos: Vector3) -> Vector3i:
	return Vector3i(
		floori(world_pos.x / cell_size),
		floori(world_pos.y / cell_size),
		floori(world_pos.z / cell_size)
	)


func grid_to_world(grid_coord: Vector3i) -> Vector3:
	return Vector3(
		(float(grid_coord.x) + 0.5) * cell_size,
		(float(grid_coord.y) + 0.5) * cell_size,
		(float(grid_coord.z) + 0.5) * cell_size
	)


func is_within_bounds(coord: Vector3i) -> bool:
	return (
		coord.x >= 0
		and coord.x < grid_size.x
		and coord.y >= 0
		and coord.y < grid_size.y
		and coord.z >= 0
		and coord.z < grid_size.z
	)


func is_within_grid_limits(coord: Vector3i) -> bool:
	return is_within_bounds(coord)
