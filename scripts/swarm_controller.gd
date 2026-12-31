# SwarmController.gd
extends Node3D

const Drone = preload("res://scripts/drone.gd")
const JointGeometry = preload("res://scripts/adjacent_joint_geometry.gd")
const RecoveryPlanner = preload("res://scripts/recovery_planner.gd")
var rng = RandomNumberGenerator.new()

@export var drone_packed_scene: PackedScene
@export var num_drones: int = 2
@export var is_rl_training: bool = true
var current_leader: Drone = null
@export var grid_manager: Node3D
@export var nfz_manager: Node3D
@export var obstacle_spawner: Node3D

@export var random_spawn: bool = true
@export var default_spawn_position: Vector3 = Vector3(1.5, 1.5, 1.5)
@export var min_drone_spawn_distance: float = 3.5 # Minimum meters between drone spawn spots

var drones: Array[Drone] = []
var swarm_failed: bool = false
var _collision_positions: Dictionary = {}
var minimum_swept_separation := INF
var collision_event: Dictionary = {}
# Most recently completed synchronized motion interval, keyed by stable IDs.
var _bumper_intervals: Dictionary = {}
var ignored_transient_bumpers := 0
var observed_bumper_callbacks := 0
var recovery_active := false
var recovery_vehicle := -1
var recovery_home: Dictionary = {}
var recovery_route: Array = []
var recovery_ticks := 0
var recovery_moves := 0
var recovery_stall_ticks := 0
var recovery_land := false
var recovery_stage := "return"
var recovery_settle_ticks := 0

func is_recovering() -> bool:
	return recovery_active

func begin_recovery(id: int, land: bool = false) -> void:
	if recovery_active or swarm_failed:
		return
	recovery_active = true
	recovery_vehicle = id
	recovery_route.clear()
	recovery_ticks = 0
	recovery_moves = 0
	recovery_stall_ticks = 0
	recovery_land = land
	recovery_stage = "return"
	recovery_settle_ticks = 0
	for drone in drones:
		var controller = drone.get_node("AIController3D")
		if controller.has_method("cancel_pending_timed_command"):
			controller.cancel_pending_timed_command()
		drone.get_node("Navigator").cancel_current_target()

func _recovery_tick() -> void:
	if not recovery_active or swarm_failed:
		return
	recovery_ticks += 1
	if recovery_ticks > 12000:
		trigger_swarm_failure("Recovery Timeout")
		return
	var drone: Drone = null
	for candidate in drones:
		if candidate.drone_id == recovery_vehicle:
			drone = candidate
			break
	if drone == null or not recovery_home.has(recovery_vehicle):
		trigger_swarm_failure("Recovery Invalid Vehicle")
		return
	var nav = drone.get_node("Navigator")
	if nav.has_target:
		return
	var domain = drone.domain_model
	var position: Vector3 = domain.estimated_position(drone.drone_id, drone.global_position) if domain != null else drone.global_position
	var cell: Vector3i = grid_manager.world_to_grid(position)
	var home: Vector3i = recovery_home[recovery_vehicle]
	var pad := Vector3i(home.x, 0, home.z)
	if recovery_land and recovery_stage == "return" and cell == home and position.distance_to(grid_manager.grid_to_world(home)) < 0.5 * grid_manager.cell_size:
		recovery_stage = "descend"
		nav.landing_approach = true
	var goal: Vector3i = pad if recovery_land and recovery_stage != "return" else home
	var goal_position: Vector3 = grid_manager.grid_to_world(goal)
	if recovery_land and recovery_stage != "return" and cell == pad and position.distance_to(goal_position) < 0.25 * grid_manager.cell_size:
		recovery_stage = "settle"
		# The navigator checks velocity and attitude in addition to position.
		# Require consecutive stable ticks before disabling the motors.
		if nav.can_land_at(goal_position):
			recovery_settle_ticks += 1
		else:
			recovery_settle_ticks = 0
		if recovery_settle_ticks >= 10:
			nav.mark_landed()
			recovery_active = false
			var verified: bool = drone.global_position.distance_to(goal_position) < 0.25 * grid_manager.cell_size
			trigger_swarm_failure("Recovery Landed" if verified else "Recovery Position Mismatch")
		return
	if not recovery_land and cell == home and position.distance_to(grid_manager.grid_to_world(home)) < 0.5 * grid_manager.cell_size:
		recovery_active = false
		# The decision uses the estimate. Independent scoring checks the true pose.
		var verified: bool = drone.global_position.distance_to(grid_manager.grid_to_world(home)) < 0.5 * grid_manager.cell_size
		trigger_swarm_failure("Recovery Completed" if verified else "Recovery Position Mismatch")
		return
	var observed: Dictionary = grid_manager.visited_cells
	if domain != null and domain.onboard_arbitration:
		observed = domain.local_free.get(drone.drone_id, {})
	elif domain != null and (domain.active or drone.get_node("AIController3D").adjacent_safety == "estimated"):
		observed = domain.known
	recovery_route = RecoveryPlanner.route(cell, goal, observed, grid_manager.grid_size)
	if recovery_land and recovery_stage == "descend" and recovery_route.is_empty():
		recovery_route = RecoveryPlanner.approach(cell, goal, observed, grid_manager.grid_size)
	if recovery_route.size() < 2:
		recovery_stall_ticks += 1
		if recovery_stall_ticks >= 120:
			trigger_swarm_failure("Recovery Unreachable")
		return
	recovery_stall_ticks = 0
	var next: Vector3i = recovery_route[1]
	if not nav.start_direct_segment(next):
		trigger_swarm_failure("Recovery Route Rejected")
		return
	recovery_moves += 1


func _pair_key(first: int, second: int) -> String:
	return "%d:%d" % [mini(first, second), maxi(first, second)]

func _enforce_adjacent_contacts() -> bool:
	var world := get_parent()
	return world != null and world.get("adjacent_safety") in ["enforce", "estimated"]

func accepts_peer_bumper(first: Node3D, second: Node3D) -> bool:
	if not _enforce_adjacent_contacts():
		return true
	observed_bumper_callbacks += 1
	var key := _pair_key(first.drone_id, second.drone_id)
	var interval: Dictionary = _bumper_intervals.get(key, {})
	# Only filter a callback when the matching, recent interval is known.
	if interval.is_empty() or Engine.get_physics_frames() - int(interval.frame) > 1:
		return true
	if not interval.box:
		ignored_transient_bumpers += 1
		return false
	return true

func _bumper_overlap(first: Node3D, second: Node3D, old_first: Vector3, old_second: Vector3) -> String:
	var world := get_parent()
	var coordinator = world.get("joint_coordinator") if world else null
	if coordinator == null:
		return "unsupported"
	var first_shapes: Array = coordinator.shapes(first)
	var second_shapes: Array = coordinator.shapes(second)
	if first_shapes.is_empty() or second_shapes.is_empty():
		return "unsupported"
	for a: Dictionary in first_shapes:
		for b: Dictionary in second_shapes:
			if a.kind == "body" and b.kind == "body":
				continue
			if JointGeometry.swept_boxes(old_first + a.offset, first.global_position + a.offset, a.half,
					old_second + b.offset, second.global_position + b.offset, b.half):
				return "bumper-area" if a.kind == "bumper" and b.kind == "bumper" else "bumper-body"
	return ""


func record_collision(source: String, first: int, second: int = -1) -> void:
	if collision_event.is_empty():
		collision_event = {"source": source, "physics_frame": Engine.get_physics_frames(),
			"pair_ids": [first, second]}


func _physics_process(_delta: float) -> void:
	if swarm_failed or not is_instance_valid(grid_manager):
		return
	for i in range(drones.size()):
		var first = drones[i]
		for j in range(i + 1, drones.size()):
			var second = drones[j]
			var relative: Vector3 = first.global_position - second.global_position
			var old_first: Vector3 = _collision_positions.get(first.get_instance_id(), first.global_position)
			var old_second: Vector3 = _collision_positions.get(second.get_instance_id(), second.global_position)
			var closest := Geometry3D.get_closest_point_to_segment(Vector3.ZERO, old_first - old_second, relative)
			minimum_swept_separation = minf(minimum_swept_separation, closest.length())
			var same_cell: bool = grid_manager.world_to_grid(first.global_position) == grid_manager.world_to_grid(second.global_position)
			var box_source := ""
			if _enforce_adjacent_contacts():
				box_source = _bumper_overlap(first, second, old_first, old_second)
				if box_source != "unsupported":
					_bumper_intervals[_pair_key(first.drone_id, second.drone_id)] = {
						"frame": Engine.get_physics_frames(), "box": not box_source.is_empty()}
			if same_cell or closest.length() < 0.65 or (not box_source.is_empty() and box_source != "unsupported"):
				var source := "same-cell" if same_cell else "swept-center" if closest.length() < 0.65 else box_source
				record_collision(source, first.drone_id, second.drone_id)
				first.get_node("AIController3D")._on_drone_collided(second)
	for drone in drones:
		_collision_positions[drone.get_instance_id()] = drone.global_position
	_recovery_tick()
var last_failure_reason: String = ""
var layout_hash := ""
var map_geometry_diagnostics: Dictionary = {}
var encounter_targeted_starts := 0
var start_state_hash := ""
var spawn_valid := false
var episode_id := 0
var episode_start_frame := 0

var _drone_colors := [
	Color(1.0, 0.2, 0.2),
	Color(0.2, 1.0, 0.2),
	Color(0.2, 0.6, 1.0),
	Color(1.0, 1.0, 0.2),
]

func _ready() -> void:
	# Check all movements before Sync captures rewards and terminal state.
	process_physics_priority = 90
	rng.randomize()

	if not drone_packed_scene:
		push_error("Assign your drone.tscn!")
		return

	set_drone_count(num_drones)

func set_drone_count(count: int) -> void:
	num_drones = maxi(count, 1)
	while drones.size() > num_drones:
		var removed: Drone = drones.pop_back()
		remove_child(removed)
		removed.queue_free()
	for i in range(drones.size(), num_drones):
		var drone: Drone = drone_packed_scene.instantiate()
		drone.name = "Drone_" + str(i)
		drone.drone_id = i
		drone.drone_color = _drone_colors[i % _drone_colors.size()]
		drone.swarm_controller = self
		drone.add_to_group("drones")

		add_child(drone)
		drones.append(drone)
	if not drones.is_empty():
		current_leader = drones[0]

func trigger_swarm_failure(reason: String = "", _agent_actions: int = -1) -> void:
	if swarm_failed:
		return
	last_failure_reason = reason
	swarm_failed = true
	var sync := get_node_or_null("../Sync")
	if sync and sync.connected:
		return # Python logs the finished training transition with accurate episode counters.
	if grid_manager is GridManager:
		grid_manager.flush_patrol_time()
		var summary := "[Episode] %s | Coverage %.2f%%" % [reason, grid_manager.get_coverage_percentage()]
		if grid_manager.is_patrol():
			var heat = grid_manager.patrol_heat
			var mean_heat := 100.0 * float(heat.score_integral) / maxf(heat.elapsed, 0.001)
			summary += " | Heat %.1f (%.2f%%) | Mean heat %.2f%% | Mean cold %.2f%%" % [
				heat.total_heat, heat.heat_percent, mean_heat, heat.mean_cold_percent()
			]
		print(summary)
	else:
		print("[Episode] ", reason)

func reset_environment() -> void:
	collision_event.clear()
	_bumper_intervals.clear()
	ignored_transient_bumpers = 0
	observed_bumper_callbacks = 0
	var world := get_parent()
	if world and world.has_method("reset_joint_episode"):
		world.reset_joint_episode()
	minimum_swept_separation = INF
	_collision_positions.clear()
	episode_id += 1
	recovery_active = false
	recovery_vehicle = -1
	recovery_home.clear()
	recovery_route.clear()
	recovery_ticks = 0
	recovery_moves = 0
	recovery_stall_ticks = 0
	recovery_land = false
	recovery_stage = "return"
	recovery_settle_ticks = 0
	if world and world.has_method("reset_domain"):
		world.reset_domain(world.domain_seed, episode_id, drones.size())
	episode_start_frame = Engine.get_physics_frames()
	swarm_failed = false
	last_failure_reason = ""

	# 1. Reset NFZs
	if not is_instance_valid(nfz_manager):
		nfz_manager = get_node_or_null("../NoFlyZoneManager")
	if is_instance_valid(nfz_manager) and nfz_manager.has_method("reset_nfz"):
		nfz_manager.reset_nfz()

	# 2. Reset Grid
	if not is_instance_valid(grid_manager):
		grid_manager = get_node_or_null("../GridManager")
	if is_instance_valid(grid_manager) and grid_manager.has_method("reset_grid"):
		grid_manager.reset_grid()

	# 3. Reset Obstacles
	if not is_instance_valid(obstacle_spawner):
		obstacle_spawner = get_node_or_null("../Obstacles")
	if is_instance_valid(obstacle_spawner) and obstacle_spawner.has_method("reset_obstacles"):
		obstacle_spawner.reset_obstacles()

	# 4. Respawn drones
	reset_swarm_pos()
	map_geometry_diagnostics = {}
	var domain_world := get_parent()
	var geometry_domain = domain_world.get_domain_model() if domain_world and domain_world.has_method("get_domain_model") else null
	if geometry_domain != null and geometry_domain.has_source("map"):
		var clearances: Array = []
		var obstacle_positions: Array = []
		for drone in drones:
			var controller := drone.get_node_or_null("AIController3D")
			var clearance := 0.0
			if is_rl_training and controller and controller.has_method("required_clearance"):
				clearance = controller.required_clearance(controller.mpc_prediction_horizon - 1)
			clearances.append(clearance)
		for body in get_tree().get_nodes_in_group("obstacles"):
			if body is Node3D and not body.is_queued_for_deletion():
				obstacle_positions.append(body.global_position)
		map_geometry_diagnostics = preload("res://scripts/map_geometry_diagnostics.gd").measure(grid_manager, drones, clearances, obstacle_positions)
		if is_instance_valid(obstacle_spawner) and "domain_geometry_record" in obstacle_spawner:
			map_geometry_diagnostics.merge(obstacle_spawner.domain_geometry_record)
		map_geometry_diagnostics["requested_starts"] = drones.size()
	if is_instance_valid(obstacle_spawner) and "encounter_record" in obstacle_spawner and not obstacle_spawner.encounter_record.is_empty():
		map_geometry_diagnostics.merge(obstacle_spawner.encounter_record)
		map_geometry_diagnostics["encounter_targeted_starts"] = encounter_targeted_starts
	for drone in drones:
		_collision_positions[drone.get_instance_id()] = drone.global_position
	if not grid_manager.reset_route_mission(drones):
		spawn_valid = false
	if not map_geometry_diagnostics.is_empty():
		map_geometry_diagnostics["generation_failed"] = not spawn_valid
	if spawn_valid:
		layout_hash = _layout_digest()
		start_state_hash = _start_digest()
	else:
		layout_hash = ""
		start_state_hash = ""
	var coordinator := get_node_or_null("../TrajectoryCoordinator")
	if coordinator:
		coordinator.reset_episode()

func reset_swarm_pos() -> void:
	var spawn_positions := _find_spawn_positions(drones.size())
	spawn_valid = spawn_positions.size() == drones.size()
	if spawn_positions.size() != drones.size():
		push_error("The grid has too few free cells to spawn the swarm.")
		return

	for i in range(drones.size()):
		var drone = drones[i]
		var world := get_parent()
		drone.domain_model = world.get_domain_model() if world and world.has_method("get_domain_model") else null
		var nav = drone.get_node_or_null("Navigator")
		if nav:
			nav.domain_model = drone.domain_model
		drone.reset_flight_state(spawn_positions[i])
		recovery_home[drone.drone_id] = grid_manager.world_to_grid(spawn_positions[i])

# Quantize world coordinates to 1e-4 units and sort unordered geometry.
func _quantized(v: Vector3) -> Array:
	return [roundi(v.x * 10000), roundi(v.y * 10000), roundi(v.z * 10000)]

func _layout_digest() -> String:
	var geometry: Array[String] = []
	var shape_cache := {}
	for body in get_tree().get_nodes_in_group("obstacles"):
		if not body is Node3D or body.is_queued_for_deletion():
			continue
		var shapes: Array = body.find_children("*", "CollisionShape3D", true, false)
		if body is CollisionShape3D:
			shapes.append(body)
		for node in shapes:
			if node.disabled or not node.shape:
				continue
			var shape: Shape3D = node.shape
			if not shape_cache.has(shape):
				var vertices: Array[String] = []
				var mesh := shape.get_debug_mesh()
				if mesh:
					for vertex in mesh.get_faces():
						vertices.append(JSON.stringify(_quantized(vertex)))
				vertices.sort()
				shape_cache[shape] = JSON.stringify(vertices).sha256_text()
			var transform: Transform3D = node.global_transform
			geometry.append(JSON.stringify([shape.get_class(), shape_cache[shape],
				_quantized(transform.origin), _quantized(transform.basis.x),
				_quantized(transform.basis.y), _quantized(transform.basis.z)]))
	geometry.sort()
	var zones: Array[String] = []
	if is_instance_valid(nfz_manager):
		for zone in nfz_manager.zones:
			var polygon: Array[String] = []
			for point in zone.polygon:
				polygon.append(JSON.stringify([roundi(point.x * 10000), roundi(point.y * 10000)]))
			var ring := _canonical_ring(polygon)
			zones.append(JSON.stringify([ring, roundi(zone.min_altitude * 10000), roundi(zone.max_altitude * 10000)]))
	zones.sort()
	var cells: Array[String] = []
	for cell in grid_manager.blocked_cells:
		cells.append(JSON.stringify([cell.x, cell.y, cell.z]))
	cells.sort()
	return JSON.stringify([1, _quantized(Vector3(grid_manager.grid_size)),
		roundi(grid_manager.cell_size * 10000), geometry, zones, cells]).sha256_text()

func _canonical_ring(points: Array[String]) -> Array:
	var best := ""
	var result: Array = []
	for direction in [1, -1]:
		for start in range(points.size()):
			var candidate: Array[String] = []
			for offset in range(points.size()):
				candidate.append(points[posmod(start + direction * offset, points.size())])
			var key := JSON.stringify(candidate)
			if best.is_empty() or key < best:
				best = key
				result = candidate
	return result

func _start_digest() -> String:
	var poses: Array = []
	for drone in drones:
		var navigator = drone.get_node("Navigator")
		poses.append([drone.drone_id, _quantized(drone.global_position), _quantized(navigator.sensor_heading)])
	var route: Array = []
	if grid_manager.is_route_mission() and grid_manager.route_mission:
		var mission = grid_manager.route_mission
		var offsets: Array = []
		for slot in mission.slots:
			offsets.append(_quantized(slot))
		route = [mission.mode, _quantized(mission.route_start), _quantized(mission.route_end), offsets]
	return JSON.stringify([1, layout_hash, poses, route]).sha256_text()

func _find_spawn_positions(count: int) -> Array[Vector3]:
	var result: Array[Vector3] = []
	encounter_targeted_starts = 0
	if not is_instance_valid(grid_manager):
		for i in range(count):
			result.append(default_spawn_position + Vector3(i * min_drone_spawn_distance, 0, 0))
		return result

	var grid_size: Vector3i = grid_manager.grid_size
	var spawn_rng: RandomNumberGenerator = rng
	var spread := min_drone_spawn_distance
	var world := get_parent()
	var domain = world.get_domain_model() if world and world.has_method("get_domain_model") else null
	var randomized: bool = domain != null and domain.has_source("map")
	if randomized:
		spawn_rng = RandomNumberGenerator.new()
		spawn_rng.seed = hash("%d:starts" % domain.episode_seed)
		spread = min_drone_spawn_distance + domain.draw("start_spread", 0) * 4.0
	# Prefer validated hover points on future mover paths in the crossing curriculum.
	if is_instance_valid(obstacle_spawner) and obstacle_spawner.has_method("encounter_spawn_candidates"):
		for point: Vector3 in obstacle_spawner.encounter_spawn_candidates():
			if result.size() == count:
				return result
			var previous_count := result.size()
			_try_spawn_cell(grid_manager.world_to_grid(point), result, spread)
			if result.size() > previous_count:
				encounter_targeted_starts += 1
	if random_spawn or randomized:
		for _attempt in range(500):
			if result.size() == count:
				return result
			var coord := Vector3i(
				spawn_rng.randi_range(1, maxi(1, grid_size.x - 2)),
				spawn_rng.randi_range(1, maxi(1, grid_size.y - 2)),
				spawn_rng.randi_range(1, maxi(1, grid_size.z - 2))
			)
			_try_spawn_cell(coord, result, spread)

	var candidates: Array[Vector3i] = []
	for x in range(grid_size.x):
		for y in range(grid_size.y):
			for z in range(grid_size.z):
				candidates.append(Vector3i(x, y, z))
	if not random_spawn and not randomized:
		var origin: Vector3i = grid_manager.world_to_grid(default_spawn_position)
		candidates.sort_custom(func(a: Vector3i, b: Vector3i) -> bool:
			return a.distance_squared_to(origin) < b.distance_squared_to(origin)
		)
	for coord in candidates:
		if result.size() == count:
			break
		_try_spawn_cell(coord, result, spread)

	return result

func _try_spawn_cell(coord: Vector3i, positions: Array[Vector3], separation: float = 0.0) -> void:
	if not grid_manager.is_cell_strictly_free(coord):
		return
	var candidate: Vector3 = grid_manager.grid_to_world(coord)
	# A free voxel can still be inside the planner's clearance radius. From
	# there even the first sample of a move directly away can be rejected.
	var clearance := 0.0
	if is_rl_training and positions.size() < drones.size():
		var controller := drones[positions.size()].get_node_or_null("AIController3D")
		if controller and controller.has_method("required_clearance"):
			# Use the largest interval requirement so the same seed gives
			# the same spawns for policies and idle baselines of any horizon.
			clearance = controller.required_clearance(controller.mpc_prediction_horizon - 1)
			for body in get_tree().get_nodes_in_group("obstacles"):
				if body is Node3D and not body.is_queued_for_deletion() and candidate.distance_to(body.global_position) < clearance:
					return
	for other in positions:
		if candidate.distance_squared_to(other) < maxf(maxf(min_drone_spawn_distance, separation), clearance) ** 2 or candidate == other:
			return
	positions.append(candidate)
