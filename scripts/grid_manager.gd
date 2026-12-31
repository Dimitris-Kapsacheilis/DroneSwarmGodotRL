
class_name GridManager
extends Node3D

@export_group("Grid Dimensions")
@export var grid_size: Vector3i = Vector3i(30, 30, 30)
@export var cell_size: float = 1.0
@export var sensor_radius: float = 3.0
@export var octree_step_size: int = 3

@export_group("Mission")
@export_enum("coverage", "patrol", "following", "formation") var mission: String = "coverage"
@export_enum("auto", "legacy", "box", "cone") var sensor_shape: String = "auto"
## Simulated seconds for a fully heated voxel to cool to zero.
@export_range(0.5, 600.0) var heat_decay_seconds := 300.0
## Zero gives uniform heat. One preserves the sensor's usual distance falloff.
@export_range(0.0, 4.0, 0.05) var heat_distance_falloff := 1.0
@export_range(0.03, 1.0) var heat_sample_seconds := 0.1
@export_range(1, 50, 1) var cone_length_voxels := 5
@export_range(10.0, 170.0) var cone_fov_degrees := 90.0
@export_range(0.05, 2.0) var trail_refresh_seconds := 0.25

@export_group("Unvisited Coverage Visualization")
@export_enum("Auto at 80%", "Always", "Off") var unvisited_display_mode := 0
@export var coverage_fog_of_war := false
var _unvisited_mesh: MultiMeshInstance3D
var _unvisited_dirty := true
var _unvisited_refresh_ms := 0

func _update_unvisited_visual() -> void:
	if DisplayServer.get_name() == "headless":
		return
	var show_cells := mission == "coverage" and (coverage_fog_of_war or unvisited_display_mode == 1 or
		(unvisited_display_mode == 0 and get_coverage_percentage() >= 80.0))
	if not show_cells:
		if is_instance_valid(_unvisited_mesh):
			_unvisited_mesh.visible = false
		return
	if not is_instance_valid(_unvisited_mesh):
		_unvisited_mesh = MultiMeshInstance3D.new()
		_unvisited_mesh.name = "UnvisitedCoverage"
		_unvisited_mesh.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		var marker := BoxMesh.new()
		marker.size = Vector3.ONE * cell_size * (1.0 if coverage_fog_of_war else 0.38)
		var material := StandardMaterial3D.new()
		material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		material.albedo_color = Color(0.27, 0.39, 0.55, 0.32) if coverage_fog_of_war else Color(1.0, 0.0, 1.0)
		material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		# Remaining pockets stay visible behind trees and visited trails.
		material.no_depth_test = not coverage_fog_of_war
		material.render_priority = 3
		marker.material = material
		var marker_instances := MultiMesh.new()
		marker_instances.transform_format = MultiMesh.TRANSFORM_3D
		marker_instances.mesh = marker
		_unvisited_mesh.multimesh = marker_instances
		add_child(_unvisited_mesh)
		_unvisited_dirty = true
	_unvisited_mesh.visible = true
	var now := Time.get_ticks_msec()
	if not _unvisited_dirty or now - _unvisited_refresh_ms < 500:
		return
	_unvisited_refresh_ms = now
	var cells: Array[Vector3i] = []
	for x in range(grid_size.x):
		for y in range(grid_size.y):
			for z in range(grid_size.z):
				var cell := Vector3i(x, y, z)
				if not visited_cells.has(cell) and is_cell_strictly_free(cell):
					cells.append(cell)
	var instances := _unvisited_mesh.multimesh
	instances.instance_count = cells.size()
	for i in range(cells.size()):
		instances.set_instance_transform(i, Transform3D(Basis.IDENTITY, grid_to_world(cells[i])))
	_unvisited_dirty = false

func set_coverage_fog_enabled(enabled: bool) -> void:
	coverage_fog_of_war = enabled
	if is_instance_valid(_unvisited_mesh):
		_unvisited_mesh.hide()
		_unvisited_mesh.queue_free()
	_unvisited_mesh = null
	_unvisited_dirty = true
	_unvisited_refresh_ms = -500
	for d_id in drone_multimeshes:
		if is_instance_valid(drone_multimeshes[d_id]):
			drone_multimeshes[d_id].visible = drone_visibility.get(d_id, true) and not (mission == "coverage" and enabled)

const PatrolHeat = preload("res://scripts/missions/patrol_heat.gd")
const RouteMission = preload("res://scripts/missions/route_mission.gd")
var route_mission
var mission_seed := 1
var _route_markers: Array[MeshInstance3D] = []
const PATROL_TRAIL_SHADER = preload("res://scripts/missions/patrol_trail.gdshader")
const HEAT_TRAIL_ID := -1
const FRONTIER_STEP := 4
const FACE_OFFSETS: Array[Vector3i] = [
	Vector3i.RIGHT, Vector3i.LEFT, Vector3i.UP, Vector3i.DOWN, Vector3i.BACK, Vector3i.FORWARD,
]
# Optional coverage coordination. Legacy behavior remains the default.
var coordinated_frontiers := false
var individual_discovery_fraction := 0.0
var _assignment_frame := -1
var _assigned_frontiers: Dictionary = {}
var _scan_discoverers: Dictionary = {}
var _discovery_credit: Dictionary = {}
var _collect_discovery := false
var _coverage_frontiers: Dictionary = {}
var patrol_heat := PatrolHeat.new()
var _heat_elapsed := 0.0
var _heat_sample_elapsed := 0.0
var _first_heat_sample := true
var _last_trail_refresh_ms := 0
var _heat_material: ShaderMaterial
var _heat_upload_time := 0.0
var sensor_sampling_enabled := true
var sensor_drone_filter := -1
var _frontier_frame := -1
var _patrol_frontier_candidates: Array[Vector3] = []

func is_patrol() -> bool:
	return mission == "patrol"

func is_route_mission() -> bool:
	return mission in ["following", "formation"]

func reset_route_mission(drones: Array) -> bool:
	for marker in _route_markers:
		marker.queue_free()
	_route_markers.clear()
	route_mission = null
	if not is_route_mission():
		return true
	route_mission = RouteMission.new()
	var valid: bool = route_mission.reset(mission, mission_seed, self, drones)
	if valid and DisplayServer.get_name() != "headless":
		for i in range(drones.size() if mission == "formation" else 1):
			var marker := MeshInstance3D.new()
			var sphere := SphereMesh.new()
			sphere.radius = 0.3
			sphere.height = 0.6
			marker.mesh = sphere
			var material := StandardMaterial3D.new()
			material.albedo_color = Color(1.0, 0.7, 0.1)
			material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
			marker.material_override = material
			add_child(marker)
			_route_markers.append(marker)
	return valid

func get_live_patrol_heat(cell: Vector3i) -> float:
	return maxf(0.0, patrol_heat.get_heat(cell, heat_decay_seconds) - _heat_elapsed / heat_decay_seconds)

func flush_patrol_time() -> void:
	if is_patrol() and _heat_elapsed > 0.0:
		patrol_heat.advance(_heat_elapsed, heat_decay_seconds, total_traversable_cells)
		_heat_elapsed = 0.0

func effective_sensor_shape() -> String:
	if sensor_shape != "auto":
		return sensor_shape
	return "cone" if is_patrol() else "legacy"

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
# Moving geometry is tracked separately so visits, heat and the mission
# denominator survive an animal passing through a cell.
var dynamic_obstacle_cells: Dictionary = {}
var _dynamic_obstacle_registry: Dictionary = {}
var _dynamic_voxel_bounds: Dictionary = {}
var blocked_cells: Dictionary = {}
var nfz_cells: Dictionary = {}

# Per-drone tracking.
var drone_visited: Dictionary = {}
var _last_coverage_scan: Dictionary = {}
var drone_colors: Dictionary = {}
var drone_multimeshes: Dictionary = {}
var drone_visibility: Dictionary = {}
var drone_mesh_dirty: Dictionary = {}

# Tracks which cells belong to each registered obstacle.
# This allows complete obstacle removal.
var obstacle_registry: Dictionary = {}
var _manual_obstacle_cells: Dictionary = {}

var total_traversable_cells: int = 0
var _total_grid_volume: int = 0

var _boundary_mesh_instance: MeshInstance3D = null


# ============================================================
# INITIALIZATION
# ============================================================

func set_extent_before_training(size: Vector3i) -> void:
	grid_size = size
	_total_grid_volume = size.x * size.y * size.z
	_create_boundary_lines()
	reset_grid()

func _ready() -> void:
	cell_size = maxf(cell_size, 0.001)
	octree_step_size = maxi(octree_step_size, 1)

	_total_grid_volume = (
		grid_size.x * grid_size.y * grid_size.z
	)

	total_traversable_cells = _total_grid_volume

	_create_boundary_lines()
	reset_grid()


func _physics_process(delta: float) -> void:
	if is_route_mission():
		if route_mission:
			route_mission.advance(delta, self, get_tree().get_nodes_in_group("drones"))
		return
	if is_patrol():
		_heat_elapsed += delta
		_heat_sample_elapsed += delta
		if not _first_heat_sample and _heat_sample_elapsed + 0.000001 < heat_sample_seconds:
			return
		flush_patrol_time()
		# Preserve fractional ticks, including when a sample period is
		# not an integer multiple of the physics step.
		if _first_heat_sample:
			_heat_sample_elapsed = 0.0
		else:
			_heat_sample_elapsed = fmod(maxf(0.0, _heat_sample_elapsed - heat_sample_seconds), heat_sample_seconds)
		_first_heat_sample = false

	if sensor_sampling_enabled:
		sample_sensor_footprints()


func _domain_model():
	var world := get_parent()
	return world.get_domain_model() if world and world.has_method("get_domain_model") else null

func sample_sensor_footprints() -> void:
	flush_patrol_time()
	var shape := effective_sensor_shape()
	var drones := get_tree().get_nodes_in_group("drones")
	if is_patrol():
		patrol_heat.begin_sensor_sample()

	_scan_discoverers.clear()
	_collect_discovery = mission == "coverage" and individual_discovery_fraction > 0.0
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
		if sensor_drone_filter >= 0 and d_id != sensor_drone_filter:
			continue

		var d_col: Color = (
			drone_node.get("drone_color")
			if _has_property(drone_node, "drone_color")
			else Color.WHITE
		)

		var domain = _domain_model()
		if domain != null and not domain.sensor_due(d_id):
			continue
		_ensure_drone_registered(d_id, d_col)
		var heading := -drone_3d.global_basis.z.normalized()
		var navigator := drone_3d.get_node_or_null("Navigator")
		if navigator:
			heading = navigator.sensor_heading
		var sensor_pos: Vector3 = domain.sensor_origin(d_id, drone_3d.global_position) if domain != null else drone_3d.global_position
		_mark_drone_visited_around(d_id, sensor_pos, heading, shape)

	_finish_discovery_sample()
	if is_patrol():
		patrol_heat.finish_sensor_sample(heat_decay_seconds)
		patrol_heat.update_percentage(total_traversable_cells)
		_frontier_frame = -1
		drone_mesh_dirty[HEAT_TRAIL_ID] = true


func _finish_discovery_sample() -> void:
	_collect_discovery = false
	for coord in _scan_discoverers:
		var observers: Array = _scan_discoverers[coord]
		for id in observers:
			_discovery_credit[id] = float(_discovery_credit.get(id, 0.0)) + 1.0 / observers.size()
	_scan_discoverers.clear()


func _process(_delta: float) -> void:
	if DisplayServer.get_name() == "headless":
		return
	_update_unvisited_visual()
	if route_mission:
		for i in range(_route_markers.size()):
			_route_markers[i].global_position = route_mission.frame + (route_mission.slots[i] if mission == "formation" else Vector3.ZERO)
	if is_patrol() and _heat_material != null:
		var since_upload := maxf(patrol_heat.elapsed + _heat_elapsed - _heat_upload_time, 0.0)
		_heat_material.set_shader_parameter("cooling_since_upload", since_upload / heat_decay_seconds)
	var now := Time.get_ticks_msec()
	if now - _last_trail_refresh_ms < trail_refresh_seconds * 1000.0:
		return
	_last_trail_refresh_ms = now
	for d_id in drone_mesh_dirty:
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
		if not is_patrol() and not drone_multimeshes.has(d_id):
			_create_drone_multimesh(d_id)
		return

	drone_visited[d_id] = {}
	drone_colors[d_id] = d_color
	drone_visibility[d_id] = true
	drone_mesh_dirty[d_id] = false

	if not is_patrol():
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
	mm.use_colors = d_id != HEAT_TRAIL_ID
	mm.use_custom_data = d_id == HEAT_TRAIL_ID

	var scale_offset := (
		1.0 - float(abs(d_id) % 5) * 0.02
	)

	var box_mesh := BoxMesh.new()
	box_mesh.size = Vector3.ONE * (
		cell_size * trail_scale * scale_offset
	)

	if d_id == HEAT_TRAIL_ID:
		_heat_material = ShaderMaterial.new()
		_heat_material.shader = PATROL_TRAIL_SHADER
		box_mesh.material = _heat_material
		mmi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	else:
		var mat := StandardMaterial3D.new()
		mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		mat.vertex_color_use_as_albedo = true
		mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		mat.blend_mode = BaseMaterial3D.BLEND_MODE_MIX
		mat.no_depth_test = false
		box_mesh.material = mat
	mm.mesh = box_mesh

	mmi.multimesh = mm
	mmi.visible = drone_visibility.get(d_id, true) and not (mission == "coverage" and coverage_fog_of_war)

	drone_multimeshes[d_id] = mmi


func _refresh_drone_trail_mesh(d_id: int) -> void:
	if DisplayServer.get_name() == "headless":
		return

	if not drone_multimeshes.has(d_id):
		return

	if d_id != HEAT_TRAIL_ID and not drone_visited.has(d_id):
		return

	var mmi: MultiMeshInstance3D = drone_multimeshes[d_id]

	if not is_instance_valid(mmi) or mmi.multimesh == null:
		return

	var mm: MultiMesh = mmi.multimesh
	if d_id == HEAT_TRAIL_ID:
		_upload_patrol_trail(mm)
		return

	var cells_dict: Dictionary = drone_visited[d_id]
	var count: int = cells_dict.size()

	mm.instance_count = count

	var base_col: Color = drone_colors.get(
		d_id,
		Color.WHITE
	)

	var idx: int = 0

	for coord in cells_dict:
		var final_col := base_col
		var visits: int = cells_dict[coord]
		final_col.a = clampf(initial_trail_alpha + (visits - 1) * trail_buildup_speed,
			initial_trail_alpha, max_trail_alpha)

		var cell_world_pos := grid_to_world(coord)

		mm.set_instance_transform(
			idx,
			Transform3D(Basis(), cell_world_pos)
		)

		mm.set_instance_color(idx, final_col)

		idx += 1


func _upload_patrol_trail(mesh: MultiMesh) -> void:
	mesh.instance_count = patrol_heat.cells.size()
	var idx := 0
	for cell in patrol_heat.cells:
		mesh.set_instance_transform(idx, Transform3D(Basis.IDENTITY, grid_to_world(cell)))
		var heat := patrol_heat.get_heat(cell, heat_decay_seconds)
		mesh.set_instance_custom_data(idx, Color(heat, 0.0, 0.0, 0.0))
		idx += 1
	_heat_upload_time = patrol_heat.elapsed
	_heat_material.set_shader_parameter("cooling_since_upload", _heat_elapsed / heat_decay_seconds)


func set_drone_trail_visible(
	d_id: int,
	is_visible: bool
) -> void:
	drone_visibility[d_id] = is_visible

	if (
		drone_multimeshes.has(d_id)
		and is_instance_valid(drone_multimeshes[d_id])
	):
		drone_multimeshes[d_id].visible = is_visible and not (mission == "coverage" and coverage_fog_of_war)



func set_all_trails_visible(is_visible: bool) -> void:
	for d_id in drone_multimeshes.keys():
		drone_visibility[d_id] = is_visible

		var mmi: MultiMeshInstance3D = drone_multimeshes[d_id]

		if not is_instance_valid(mmi):
			continue

		mmi.visible = is_visible and not (mission == "coverage" and coverage_fog_of_war)



# ============================================================
# COVERAGE & VISITATION
# ============================================================

func _mark_drone_visited_around(
	d_id: int,
	world_pos: Vector3,
	heading: Vector3,
	shape: String
) -> void:
	var domain = _domain_model()
	var radius: float = domain.sensor_radius(d_id, sensor_radius) if domain != null else sensor_radius
	if shape == "cone":
		_scan_cone(d_id, world_pos, heading)
		return

	var center_coord := world_to_grid(world_pos)

	# A sensor can reach additional centers before leaving its current cell.
	# Count a visit only once per occupied cell, even when rescanning.
	var patrol := is_patrol()
	var new_center := true
	if not patrol:
		var scan := [world_pos, shape, radius, domain.tick if domain != null and domain.has_source("sensing") else -1]
		if _last_coverage_scan.has(d_id):
			var previous: Array = _last_coverage_scan[d_id]
			if previous == scan:
				return
			new_center = world_to_grid(previous[0]) != center_coord
		_last_coverage_scan[d_id] = scan

	# Clip the iteration bounds before scanning. Even a very small grid
	# can have a sensor spanning thousands of cells at fine resolutions.
	var extent := Vector3i.ONE * ceili(radius / cell_size)
	var first := (center_coord - extent).max(Vector3i.ZERO)
	var last := (center_coord + extent).min(grid_size - Vector3i.ONE)
	var range_limit := radius * (sqrt(3.0) if shape == "box" else 1.0)
	var changed := false
	var drone_cells: Dictionary = drone_visited[d_id]

	for x in range(first.x, last.x + 1):
		for y in range(first.y, last.y + 1):
			for z in range(first.z, last.z + 1):
				var coord := Vector3i(x, y, z)
				var cell_world := grid_to_world(coord)

				var offset := cell_world - world_pos
				var distance := offset.length()
				if shape == "box":
					if maxf(absf(offset.x), maxf(absf(offset.y), absf(offset.z))) > radius:
						continue
				elif distance > radius:
					continue

				if not is_cell_strictly_free(coord):
					if domain != null and is_obstacle_cell(coord) and sensor_line_of_sight(world_pos, coord, true):
						_record_obstacle_return(domain, d_id, coord)
					continue
				if not sensor_line_of_sight(world_pos, coord):
					continue

				if domain != null and not domain.returns_cell(d_id, coord):
					continue
				_record_sensor_visit(coord, d_id)
				if patrol:
					var strength := clampf(1.0 - distance / maxf(range_limit, 0.001), 0.05, 1.0)
					_deposit_sensor_heat(d_id, coord, strength)

				elif new_center or not drone_cells.has(coord):
					drone_cells[coord] = int(drone_cells.get(coord, 0)) + 1
					changed = true

	if changed:
		drone_mesh_dirty[d_id] = true


func _scan_cone(d_id: int, origin: Vector3, heading: Vector3) -> void:
	var forward := heading.normalized()
	if forward.is_zero_approx():
		forward = Vector3.FORWARD
	var domain = _domain_model()
	var scale_factor: float = domain.sensor_radius(d_id, sensor_radius) / sensor_radius if domain != null and sensor_radius > 0.0 else 1.0
	var depth := cone_length_voxels * cell_size * scale_factor
	var fov: float = domain.sensor_fov(d_id, cone_fov_degrees) if domain != null else cone_fov_degrees
	var spread := tan(deg_to_rad(fov * 0.5))
	var base := origin + forward * depth
	var base_extent := Vector3(
		sqrt(maxf(0.0, 1.0 - forward.x * forward.x)),
		sqrt(maxf(0.0, 1.0 - forward.y * forward.y)),
		sqrt(maxf(0.0, 1.0 - forward.z * forward.z))
	) * (depth * spread + cell_size * 0.5)
	var first := world_to_grid(origin.min(base - base_extent)).max(Vector3i.ZERO)
	var last := world_to_grid(origin.max(base + base_extent)).min(grid_size - Vector3i.ONE)
	var drone_cells: Dictionary = drone_visited[d_id]
	var patrol := is_patrol()
	for x in range(first.x, last.x + 1):
		for y in range(first.y, last.y + 1):
			for z in range(first.z, last.z + 1):
				var cell := Vector3i(x, y, z)
				var offset := grid_to_world(cell) - origin
				var forward_distance := offset.dot(forward)
				if forward_distance <= 0.0 or forward_distance > depth + 0.0001:
					continue
				var radius := maxf(cell_size * 0.5, forward_distance * spread)
				var lateral_squared := maxf(0.0, offset.length_squared() - forward_distance * forward_distance)
				if lateral_squared > radius * radius:
					continue
				if not is_cell_strictly_free(cell):
					if domain != null and is_obstacle_cell(cell) and sensor_line_of_sight(origin, cell, true):
						_record_obstacle_return(domain, d_id, cell)
					continue
				if not sensor_line_of_sight(origin, cell):
					continue
				if domain != null and not domain.returns_cell(d_id, cell):
					continue
				_record_sensor_visit(cell, d_id)
				if patrol:
					var depth_heat := lerpf(1.0, 0.22, forward_distance / depth)
					var edge_heat := lerpf(1.0, 0.65, sqrt(lateral_squared) / radius)
					_deposit_sensor_heat(d_id, cell, depth_heat * edge_heat)
				else:
					drone_cells[cell] = int(drone_cells.get(cell, 0)) + 1
					drone_mesh_dirty[d_id] = true


func _record_obstacle_return(domain, drone_id: int, cell: Vector3i) -> void:
	if domain.active:
		var detected: bool = domain.detects_occupied(drone_id, cell)
		domain.stats["hazard_scan_samples"] = int(domain.stats.get("hazard_scan_samples", 0)) + 1
		if not detected:
			domain.stats["missed_hazard_samples"] = int(domain.stats.get("missed_hazard_samples", 0)) + 1
	if domain.active or domain.onboard_arbitration or (get_parent() != null and get_parent().get("adjacent_safety") == "estimated"):
		if domain.detects_occupied(drone_id, cell):
			domain.record_occupied(drone_id, cell, self)
		else:
			domain.record_false_free(drone_id, cell, self)

## Trace the sensor ray through occupied voxels. No-fly zones are virtual
## boundaries and do not occlude light. Check all cells touched at edge ties.
func sensor_line_of_sight(origin: Vector3, target: Vector3i, allow_target_obstacle: bool = false) -> bool:
	var cell := world_to_grid(origin)
	if not is_within_bounds(cell) or not is_within_bounds(target):
		return false
	if obstacle_cells.has(cell) or blocked_cells.has(cell):
		return false
	var direction := grid_to_world(target) - origin
	var step := Vector3i.ZERO
	var next_t := Vector3(INF, INF, INF)
	var delta_t := Vector3(INF, INF, INF)
	for axis in range(3):
		if absf(direction[axis]) < 0.000001:
			continue
		step[axis] = 1 if direction[axis] > 0.0 else -1
		var boundary := (float(cell[axis]) + (1.0 if step[axis] > 0 else 0.0)) * cell_size
		next_t[axis] = (boundary - origin[axis]) / direction[axis]
		delta_t[axis] = cell_size / absf(direction[axis])
	while cell != target:
		var crossing := minf(next_t.x, minf(next_t.y, next_t.z))
		if is_inf(crossing) or crossing > 1.00001:
			return false
		var axes := 0
		for axis in range(3):
			if absf(next_t[axis] - crossing) < 0.00001:
				axes |= 1 << axis
		for subset in range(1, 8):
			if (subset & axes) != subset:
				continue
			var touched := cell
			for axis in range(3):
				if subset & (1 << axis):
					touched[axis] += step[axis]
			if allow_target_obstacle and touched == target:
				continue
			if is_obstacle_cell(touched) or blocked_cells.has(touched):
				return false
		for axis in range(3):
			if axes & (1 << axis):
				cell[axis] += step[axis]
				next_t[axis] += delta_t[axis]
	return true


func _deposit_sensor_heat(drone_id: int, cell: Vector3i, strength: float) -> void:
	patrol_heat.offer_sensor_heat(drone_id, cell, pow(strength, heat_distance_falloff), heat_decay_seconds)


func get_warm_voxel_percentage() -> float:
	return 100.0 * patrol_heat.cells.size() / maxi(1, total_traversable_cells)


func get_coverage_percentage() -> float:
	if total_traversable_cells <= 0:
		return 0.0

	return (
		float(visited_cells.size())
		/ float(total_traversable_cells)
	) * 100.0


func reset_grid() -> void:
	clear_sensor_history()
	obstacle_cells.clear()
	blocked_cells.clear()
	nfz_cells.clear()
	obstacle_registry.clear()
	dynamic_obstacle_cells.clear()
	_dynamic_obstacle_registry.clear()
	_dynamic_voxel_bounds.clear()
	_manual_obstacle_cells.clear()

	var nfz_manager := get_node_or_null("../NoFlyZoneManager")
	if is_instance_valid(nfz_manager) and nfz_manager.has_method("populate_blocked_cells"):
		nfz_manager.populate_blocked_cells(self)
	_update_total_traversable_count()


func clear_sensor_history() -> void:
	_unvisited_dirty = true
	patrol_heat.reset()
	_frontier_frame = -1
	_heat_elapsed = 0.0
	_heat_sample_elapsed = 0.0
	_first_heat_sample = true
	if is_patrol() and not drone_multimeshes.has(HEAT_TRAIL_ID):
		_create_drone_multimesh(HEAT_TRAIL_ID)
	if drone_multimeshes.has(HEAT_TRAIL_ID):
		drone_multimeshes[HEAT_TRAIL_ID].visible = is_patrol() and drone_visibility.get(HEAT_TRAIL_ID, true)
		drone_multimeshes[HEAT_TRAIL_ID].multimesh.instance_count = 0
	visited_cells.clear()
	_assignment_frame = -1
	_assigned_frontiers.clear()
	_scan_discoverers.clear()
	_discovery_credit.clear()
	_coverage_frontiers.clear()
	_last_coverage_scan.clear()

	for d_id in drone_visited.keys():
		drone_visited[d_id].clear()

		drone_mesh_dirty[d_id] = true

		if (
			drone_multimeshes.has(d_id)
			and is_instance_valid(drone_multimeshes[d_id])
		):
			var mm: MultiMesh = drone_multimeshes[d_id].multimesh

			if mm != null:
				mm.instance_count = 0

func _update_total_traversable_count() -> void:
	_unvisited_dirty = true
	var blocked_count := obstacle_cells.size()

	for coord in blocked_cells:
		if not obstacle_cells.has(coord):
			blocked_count += 1
	for coord in nfz_cells:
		if not obstacle_cells.has(coord) and not blocked_cells.has(coord):
			blocked_count += 1

	total_traversable_cells = maxi(0, _total_grid_volume - blocked_count)
	_last_coverage_scan.clear()
	_frontier_frame = -1
	if is_patrol():
		patrol_heat.update_percentage(total_traversable_cells)


# ============================================================
# BLOCKED CELL MANAGEMENT
# ============================================================

func register_blocked_cell(coord: Vector3i) -> void:
	if not is_within_bounds(coord) or blocked_cells.has(coord):
		return

	flush_patrol_time()
	blocked_cells[coord] = true
	_erase_sensor_cell(coord)
	_update_total_traversable_count()


func unregister_blocked_cell(coord: Vector3i) -> void:
	if not blocked_cells.has(coord):
		return
	flush_patrol_time()
	blocked_cells.erase(coord)
	_restore_frontier(coord)
	_update_total_traversable_count()


# ============================================================
# OBSTACLE REGISTRATION
# ============================================================

func update_dynamic_obstacle(body: Node3D) -> void:
	var key := body.get_instance_id()
	var previous: Dictionary = _dynamic_obstacle_registry.get(key, {})
	# Rebuild only when a collider's conservative voxel bounds change.
	var bounds := _dynamic_bounds(body)
	if _dynamic_voxel_bounds.get(key) == bounds:
		return
	_dynamic_voxel_bounds[key] = bounds
	var current := _dynamic_footprint(bounds)
	for coord in previous:
		if not current.has(coord):
			var owners := int(dynamic_obstacle_cells.get(coord, 0)) - 1
			if owners <= 0:
				dynamic_obstacle_cells.erase(coord)
			else:
				dynamic_obstacle_cells[coord] = owners
	for coord in current:
		if not previous.has(coord):
			dynamic_obstacle_cells[coord] = int(dynamic_obstacle_cells.get(coord, 0)) + 1
	_dynamic_obstacle_registry[key] = current
	var cleanup := remove_dynamic_obstacle.bind(key)
	if not body.tree_exiting.is_connected(cleanup):
		body.tree_exiting.connect(cleanup, CONNECT_ONE_SHOT)

func _dynamic_bounds(body: Node3D) -> Array:
	var bounds: Array = []
	for child in body.get_children():
		var collider := child as CollisionShape3D
		if collider == null or collider.disabled or collider.shape == null:
			continue
		var size := Vector3.ZERO
		if collider.shape is BoxShape3D:
			size = (collider.shape as BoxShape3D).size
		elif collider.shape is SphereShape3D:
			size = Vector3.ONE * (collider.shape as SphereShape3D).radius * 2.0
		elif collider.shape is CapsuleShape3D:
			var capsule := collider.shape as CapsuleShape3D
			size = Vector3(capsule.radius * 2.0, capsule.height, capsule.radius * 2.0)
		else:
			continue
		var world_bounds := collider.global_transform * AABB(-size * 0.5, size)
		var first := world_to_grid(world_bounds.position).max(Vector3i.ZERO)
		var end := Vector3i((world_bounds.end / cell_size).ceil()).min(grid_size)
		bounds.append([first, end])
	return bounds

func _dynamic_footprint(bounds: Array) -> Dictionary:
	# Conservative world-aligned voxel bounds for supported compound shapes.
	var cells := {}
	for pair in bounds:
		var first: Vector3i = pair[0]
		var end: Vector3i = pair[1]
		for x in range(first.x, end.x):
			for y in range(first.y, end.y):
				for z in range(first.z, end.z):
					cells[Vector3i(x, y, z)] = true
	return cells

func remove_dynamic_obstacle(key: int) -> void:
	if not _dynamic_obstacle_registry.has(key):
		return
	for coord in _dynamic_obstacle_registry[key]:
		var owners := int(dynamic_obstacle_cells.get(coord, 0)) - 1
		if owners <= 0:
			dynamic_obstacle_cells.erase(coord)
		else:
			dynamic_obstacle_cells[coord] = owners
	_dynamic_obstacle_registry.erase(key)
	_dynamic_voxel_bounds.erase(key)

func is_obstacle_cell(coord: Vector3i) -> bool:
	return obstacle_cells.has(coord) or dynamic_obstacle_cells.has(coord)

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

		cells = _obstacle_footprint(target)
		# Registration follows the lifetime of the node, including removals
		# outside the obstacle spawner. Re-registration must stay idempotent.
		var cleanup := _unregister_node.bind(key)
		if not target.tree_exiting.is_connected(cleanup):
			target.tree_exiting.connect(cleanup, CONNECT_ONE_SHOT)

	elif target is Vector3:
		cells = _get_single_obstacle_cell(
			world_to_grid(target)
		)

	elif target is Vector3i:
		cells = _get_single_obstacle_cell(target)

	else:
		return

	if key == -1:
		if cells.is_empty():
			return
		var coord: Vector3i = cells.keys()[0]
		if _manual_obstacle_cells.has(coord):
			return
		_manual_obstacle_cells[coord] = true

	flush_patrol_time()
	if key != -1:
		if obstacle_registry.has(key):
			_remove_obstacle_cells(obstacle_registry[key])

		obstacle_registry[key] = cells.keys()

	_apply_obstacle_cells(cells)
	_update_total_traversable_count()


func _unregister_node(key: int) -> void:
	if not obstacle_registry.has(key):
		return
	flush_patrol_time()
	_remove_obstacle_cells(obstacle_registry[key])
	obstacle_registry.erase(key)
	_update_total_traversable_count()


func unregister_obstacle(target) -> void:
	if target is Array:
		for item in target:
			unregister_obstacle(item)
	elif target is Node3D:
		_unregister_node(target.get_instance_id())
	elif target is Vector3 or target is Vector3i:
		var coord: Vector3i = world_to_grid(target) if target is Vector3 else target
		if _manual_obstacle_cells.erase(coord):
			flush_patrol_time()
			_remove_obstacle_cells([coord])
			_update_total_traversable_count()


func _obstacle_footprint(body: Node3D) -> Dictionary:
	var cells := {}
	var has_shape := false
	for child in body.get_children():
		var collider := child as CollisionShape3D
		if collider == null or collider.shape == null:
			continue
		has_shape = true
		if collider.disabled:
			continue
		var shape := collider.shape
		if shape is BoxShape3D:
			# Include the child's offset and scale. For a rotated box use
			# its conservative world-aligned bounds.
			var bounds := collider.global_transform * AABB(-shape.size * 0.5, shape.size)
			cells.merge(_get_box_obstacle_cells(bounds.get_center(), bounds.size))
		elif shape is SphereShape3D:
			var scale_factor := collider.global_basis.get_scale().abs()
			cells.merge(_get_sphere_obstacle_cells(collider.global_position, shape.radius * scale_factor[scale_factor.max_axis_index()]))
		else:
			cells.merge(_get_single_obstacle_cell(world_to_grid(collider.global_position)))
	if has_shape:
		return cells
	if "radius" in body:
		return _get_sphere_obstacle_cells(body.global_position, float(body.get("radius")))
	if "size" in body and body.get("size") is Vector3:
		return _get_box_obstacle_cells(body.global_position, body.get("size"))
	return _get_single_obstacle_cell(world_to_grid(body.global_position))


func _get_single_obstacle_cell(
	coord: Vector3i
) -> Dictionary:
	var result: Dictionary = {}

	if is_within_bounds(coord):
		result[coord] = true

	return result


func _get_sphere_obstacle_cells(world_pos: Vector3, radius: float) -> Dictionary:
	if radius <= 0.0:
		return _get_single_obstacle_cell(world_to_grid(world_pos))
	var cells := _get_box_obstacle_cells(world_pos, Vector3.ONE * (2.0 * radius))
	var half_cell := Vector3.ONE * (cell_size * 0.5)
	for coord in cells.keys():
		var center := grid_to_world(coord)
		var closest := world_pos.clamp(center - half_cell, center + half_cell)
		if world_pos.distance_squared_to(closest) >= radius * radius:
			cells.erase(coord)
	return cells


func _get_box_obstacle_cells(world_pos: Vector3, box_size: Vector3) -> Dictionary:
	var cells := {}
	var half := box_size.abs() * 0.5
	# Positive-volume overlap only. A face on the far edge of a cell
	# does not occupy the entire next layer of voxels.
	var first := world_to_grid(world_pos - half).max(Vector3i.ZERO)
	var end := Vector3i(((world_pos + half) / cell_size).ceil()).min(grid_size)
	for x in range(first.x, end.x):
		for y in range(first.y, end.y):
			for z in range(first.z, end.z):
				cells[Vector3i(x, y, z)] = true
	return cells


func _apply_obstacle_cells(cells: Dictionary) -> void:
	_last_coverage_scan.clear()
	for coord in cells:
		var owners: int = obstacle_cells.get(coord, 0)
		obstacle_cells[coord] = owners + 1
		if owners == 0:
			_erase_sensor_cell(coord)


func _erase_sensor_cell(coord: Vector3i) -> void:
	_unvisited_dirty = true
	_coverage_frontiers.erase(coord)
	if visited_cells.erase(coord) and not is_patrol():
		for offset in FACE_OFFSETS:
			var neighbor := coord + offset
			if _coverage_frontiers.has(neighbor) and not _has_visited_neighbor(neighbor):
				_coverage_frontiers.erase(neighbor)
	var was_warm := patrol_heat.cells.has(coord)
	patrol_heat.forget_cell(coord, heat_decay_seconds)
	if was_warm:
		drone_mesh_dirty[HEAT_TRAIL_ID] = true
	for d_id in drone_visited:
		if drone_visited[d_id].erase(coord):
			drone_mesh_dirty[d_id] = true


func _remove_obstacle_cells(cells: Array) -> void:
	_last_coverage_scan.clear()
	for coord in cells:
		var owners: int = obstacle_cells.get(coord, 0)
		if owners <= 1:
			obstacle_cells.erase(coord)
			_restore_frontier(coord)
		else:
			obstacle_cells[coord] = owners - 1


func is_cell_strictly_free(coord: Vector3i, allow_nfz: bool = false) -> bool:
	if not is_within_bounds(coord):
		return false

	return (
		not is_obstacle_cell(coord)
		and not blocked_cells.has(coord)
		and (allow_nfz or not nfz_cells.has(coord))
	)

# Experimental policy view. Bounds and published no-fly zones are known a priori.
# Unknown occupancy is never treated as free by the safety checker.
func policy_cell_free(coord: Vector3i, allow_nfz: bool = false, vehicle_id: int = -1) -> bool:
	var domain = _domain_model()
	if domain == null:
		return false
	if domain.onboard_arbitration:
		return is_within_bounds(coord) and (allow_nfz or not nfz_cells.has(coord)) and domain.local_free.get(vehicle_id, {}).has(coord) and not domain.local_occupied.get(vehicle_id, {}).has(coord)
	return is_within_bounds(coord) and (allow_nfz or not nfz_cells.has(coord)) and domain.known.has(coord) and not domain.estimated_occupied.has(coord)

func policy_trace_safe(from_coord: Vector3i, to_coord: Vector3i, allow_nfz: bool = false, vehicle_id: int = -1) -> bool:
	if not policy_cell_free(from_coord, allow_nfz, vehicle_id) or not policy_cell_free(to_coord, allow_nfz, vehicle_id):
		return false
	var delta := to_coord - from_coord
	if delta.abs().x > 1 or delta.abs().y > 1 or delta.abs().z > 1:
		return false
	for axis in range(3):
		if delta[axis] == 0:
			continue
		var step := Vector3i.ZERO
		step[axis] = delta[axis]
		if not policy_cell_free(from_coord + step, allow_nfz, vehicle_id):
			return false
		if delta.length_squared() == 3 and not policy_cell_free(to_coord - step, allow_nfz, vehicle_id):
			return false
	return true


# ============================================================
# PATH & STEP SAFETY
# ============================================================

func trace_direct_cells(from_coord: Vector3i, to_coord: Vector3i, allow_nfz: bool = false) -> Array[Vector3i]:
	# A moving animal can enter the drone's current voxel. Permit departure
	# from that voxel while retaining static and destination checks.
	var start_free := is_within_bounds(from_coord) and not obstacle_cells.has(from_coord) and not blocked_cells.has(from_coord) and (allow_nfz or not nfz_cells.has(from_coord))
	if not start_free or not is_cell_strictly_free(to_coord, allow_nfz):
		return []
	var offset := to_coord - from_coord
	var steps := maxi(abs(offset.x), maxi(abs(offset.y), abs(offset.z)))
	var route: Array[Vector3i] = [from_coord]
	for step in range(1, steps):
		# Interpolate absolute grid coordinates so ties pick the same voxel
		# when tracing a segment in the opposite direction.
		var weighted := from_coord * (steps - step) + to_coord * step
		var next := Vector3i(
			roundi(weighted.x / float(steps)),
			roundi(weighted.y / float(steps)),
			roundi(weighted.z / float(steps))
		)
		if not is_cell_strictly_free(next, allow_nfz) or not _is_diagonal_step_safe(route.back(), next, allow_nfz):
			return []
		route.append(next)
	if steps > 0:
		if not _is_diagonal_step_safe(route.back(), to_coord, allow_nfz):
			return []
		route.append(to_coord)
	return route


func is_straight_path_safe(
	from_coord: Vector3i,
	to_coord: Vector3i,
	allow_nfz: bool = false
) -> bool:
	return not trace_direct_cells(from_coord, to_coord, allow_nfz).is_empty()


func is_straight_path_hazardous(
	from_coord: Vector3i,
	to_coord: Vector3i,
	allow_nfz: bool = false
) -> bool:
	return not is_straight_path_safe(from_coord, to_coord, allow_nfz)


func get_adjacent_octree_center(
	current_coord: Vector3i,
	direction_idx: int
) -> Vector3i:
	if direction_idx < 0 or direction_idx >= FACE_OFFSETS.size():
		return current_coord
	return current_coord + FACE_OFFSETS[direction_idx] * octree_step_size


# ============================================================
# FRONTIER DETECTION
# ============================================================

func _record_sensor_visit(coord: Vector3i, drone_id: int) -> void:
	var domain = _domain_model()
	if domain != null:
		var world := get_parent()
		var estimated: bool = world != null and world.get("adjacent_safety") == "estimated"
		if domain.active and visited_cells.has(coord) and not drone_visited[drone_id].has(coord):
			domain.stats["duplicate_discoveries"] = int(domain.stats.get("duplicate_discoveries", 0)) + 1
		if domain.active or estimated:
			domain.record_discovery(drone_id, coord, self)
	if _collect_discovery:
		if not visited_cells.has(coord):
			_scan_discoverers[coord] = [drone_id]
		elif _scan_discoverers.has(coord) and not _scan_discoverers[coord].has(drone_id):
			_scan_discoverers[coord].append(drone_id)
	_mark_visited(coord)


func take_discovery_credit(drone_id: int) -> float:
	var credit := float(_discovery_credit.get(drone_id, 0.0))
	_discovery_credit.erase(drone_id)
	return credit


func _mark_visited(coord: Vector3i) -> void:
	if visited_cells.has(coord):
		return
	visited_cells[coord] = true
	_unvisited_dirty = true
	if is_patrol():
		return
	# Maintain the exact coverage boundary as cells are discovered. A
	# strided scan can miss a whole pocket of unexplored cells.
	_coverage_frontiers.erase(coord)
	for offset in FACE_OFFSETS:
		var neighbor := coord + offset
		if not visited_cells.has(neighbor) and is_cell_strictly_free(neighbor):
			_coverage_frontiers[neighbor] = grid_to_world(neighbor)


func _restore_frontier(coord: Vector3i) -> void:
	if not is_patrol() and is_cell_strictly_free(coord) and _has_visited_neighbor(coord):
		_coverage_frontiers[coord] = grid_to_world(coord)


# Greedily assign distinct, spatially separated boundary cells to the swarm.
# Cache once per physics frame so all agents see the same allocation.
func _policy_frontiers() -> Array:
	var domain = _domain_model()
	var world := get_parent()
	var estimated: bool = world != null and world.get("adjacent_safety") == "estimated"
	if domain != null and (domain.active or estimated) and mission == "coverage":
		return domain.frontiers.values()
	return _coverage_frontiers.values()

func assigned_frontier(drone_id: int) -> Vector3:
	var frame := Engine.get_physics_frames()
	if _assignment_frame != frame:
		_assignment_frame = frame
		_assigned_frontiers.clear()
		var positions: Dictionary = {}
		for node in get_tree().get_nodes_in_group("drones"):
			if is_instance_valid(node) and node is Node3D and _has_property(node, "drone_id"):
				var id := int(node.get("drone_id"))
				var position: Vector3 = (node as Node3D).global_position
				var domain = _domain_model()
				if domain != null and domain.active:
					position = domain.estimated_position(id, position)
					if domain.has_source("communications"):
						position = domain.peer_state(id, id, position, Vector3.ZERO).pos
				positions[id] = position
		var ids := positions.keys()
		ids.sort()
		var chosen: Array[Vector3] = []
		while not ids.is_empty():
			var best_id := -1
			var best_pos := Vector3.INF
			var best_cost := INF
			for id in ids:
				for candidate: Vector3 in _policy_frontiers():
					var separated := true
					for prior in chosen:
						if candidate.distance_squared_to(prior) < 9.0 * cell_size * cell_size:
							separated = false
							break
					if not separated:
						continue
					var cost: float = candidate.distance_squared_to(positions[id])
					if cost < best_cost or (is_equal_approx(cost, best_cost) and
						(best_id < 0 or int(id) < best_id or (int(id) == best_id and _frontier_less(candidate, best_pos)))):
						best_cost = cost
						best_id = int(id)
						best_pos = candidate
			if best_id < 0:
				break
			_assigned_frontiers[best_id] = best_pos
			chosen.append(best_pos)
			ids.erase(best_id)
	var target: Vector3 = _assigned_frontiers.get(drone_id, Vector3.INF)
	var domain = _domain_model()
	return domain.frontier_assignment(drone_id, target) if domain != null else target


func _frontier_less(a: Vector3, b: Vector3) -> bool:
	if a.x != b.x:
		return a.x < b.x
	if a.y != b.y:
		return a.y < b.y
	return a.z < b.z


func get_frontier_centroids(
	max_count: int,
	observer_position: Vector3 = Vector3.ZERO,
	observer_id: int = -1
) -> Array[Vector3]:
	var frontiers: Array[Vector3] = []
	if max_count <= 0:
		return frontiers

	var distances: Array[float] = []
	var candidates: Array = [] if is_route_mission() else (_get_patrol_frontier_candidates() if is_patrol() else _policy_frontiers())
	var model = _domain_model()
	if model != null and model.onboard_arbitration:
		candidates = model.local_frontiers.get(observer_id, {}).values()
	for world_pos: Vector3 in candidates:
		var distance := world_pos.distance_squared_to(observer_position)
		if frontiers.size() == max_count and distance >= distances[-1]:
			continue
		var index := distances.bsearch(distance, false)
		distances.insert(index, distance)
		frontiers.insert(index, world_pos)
		if frontiers.size() > max_count:
			distances.pop_back()
			frontiers.pop_back()
	return frontiers


func _get_patrol_frontier_candidates() -> Array[Vector3]:
	var frame := Engine.get_physics_frames()
	if frame == _frontier_frame:
		return _patrol_frontier_candidates
	_frontier_frame = frame
	_patrol_frontier_candidates.clear()
	for x in range(0, grid_size.x, FRONTIER_STEP):
		for y in range(0, grid_size.y, FRONTIER_STEP):
			for z in range(0, grid_size.z, FRONTIER_STEP):
				var coord := Vector3i(x, y, z)
				if is_cell_strictly_free(coord) and get_live_patrol_heat(coord) < 0.2:
					_patrol_frontier_candidates.append(grid_to_world(coord))
	return _patrol_frontier_candidates


func _has_visited_neighbor(coord: Vector3i) -> bool:
	for neighbor in FACE_OFFSETS:
		if visited_cells.has(coord + neighbor):
			return true

	return false


# ============================================================
# PATHFINDING (3D A*)
# ============================================================

# Keep the cheapest candidate at the end for O(1) removal. An improved
# route supersedes the older entry without searching the queue for it.
class PathCandidate:
	var cell: Vector3i
	var cost: float
	var estimate: float

	func _init(coord: Vector3i, distance: float, remaining: float) -> void:
		cell = coord
		cost = distance
		estimate = distance + remaining

	static func more_expensive(a: PathCandidate, b: PathCandidate) -> bool:
		if a.estimate == b.estimate:
			return a.cost < b.cost
		return a.estimate > b.estimate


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

	if not is_cell_strictly_free(start_coord) or not is_cell_strictly_free(target_coord):
		return []

	var open_set: Array[PathCandidate] = [PathCandidate.new(start_coord, 0.0, _heuristic(start_coord, target_coord))]
	var came_from: Dictionary = {}
	var g_score: Dictionary = {start_coord: 0.0}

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

	while not open_set.is_empty():
		var entry: PathCandidate = open_set.pop_back()
		var current := entry.cell
		if entry.cost > g_score[current]:
			continue
		if current == target_coord:
			return _reconstruct_path(came_from, current)

		for offset in NEIGHBORS:
			var neighbor := current + offset
			var distance := entry.cost + sqrt(float(offset.length_squared()))
			if distance >= float(g_score.get(neighbor, INF)):
				continue
			if not is_cell_strictly_free(neighbor) or not _is_diagonal_step_safe(current, neighbor):
				continue
			came_from[neighbor] = current
			g_score[neighbor] = distance
			var candidate := PathCandidate.new(neighbor, distance, _heuristic(neighbor, target_coord))
			var index := open_set.bsearch_custom(candidate, PathCandidate.more_expensive)
			open_set.insert(index, candidate)

	return []


func _is_diagonal_step_safe(
	from_coord: Vector3i,
	to_coord: Vector3i,
	allow_nfz: bool = false
) -> bool:
	# All intermediate face and edge neighbors of an adjacent diagonal
	# must be free, including the ones seen only from the destination.
	var delta := to_coord - from_coord
	var axes := delta.length_squared()
	if axes <= 1:
		return true
	for axis in range(3):
		if delta[axis] == 0:
			continue
		var step := Vector3i.ZERO
		step[axis] = delta[axis]
		if not is_cell_strictly_free(from_coord + step, allow_nfz):
			return false
		if axes == 3 and not is_cell_strictly_free(to_coord - step, allow_nfz):
			return false
	return true


func _heuristic(a: Vector3i, b: Vector3i) -> float:
	# The 18-connected grid allows pairs of different axes in one move.
	var delta := (a - b).abs()
	var total := delta.x + delta.y + delta.z
	var longest := maxi(delta.x, maxi(delta.y, delta.z))
	var pairs := mini(total >> 1, total - longest)
	return total - (2.0 - sqrt(2.0)) * pairs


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
