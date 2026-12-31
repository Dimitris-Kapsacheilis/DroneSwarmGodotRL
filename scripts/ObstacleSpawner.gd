# ObstacleSpawner.gd
class_name ObstacleSpawner
extends Node3D

const SharedArena = preload("res://scripts/airsim/shared_arena.gd")
const ForestTree = preload("res://scripts/maps/forest_tree.gd")

@export_group("Moving Wildlife")
@export var moving_wildlife := false
@export_range(0, 20, 1) var birds := 3
@export_range(0, 20, 1) var squirrels := 3
@export_range(0, 20, 1) var deer := 3
const Wildlife = preload("res://scripts/maps/wildlife.gd")
var wildlife_episode := 0

@export_group("Moving Encounters")
@export_enum("off", "mixed", "crossing") var moving_encounters := "off"
const MovingBox = preload("res://scripts/maps/moving_box.gd")
var encounter_record: Dictionary = {}

@export_group("Training Map")
@export_enum("standard", "forest") var training_map := "standard"
@export var forest_seed := 1
@export var randomize_forest_each_episode := true
var repeat_forest_layout := false
@export_range(1, 200, 1) var forest_tree_count_min := 8
@export_range(1, 200, 1) var forest_tree_count_max := 80
@export_range(0.05, 0.98, 0.01) var forest_random_height_min := 0.15
@export_range(0.05, 0.98, 0.01) var forest_random_height_max := 0.98
@export_range(2.5, 8.0, 0.1) var forest_spacing := 4.0
## Mean tree height as a fraction of the map's vertical extent.
@export_range(0.1, 0.98, 0.01) var forest_height_fraction := 0.8
## Maximum proportional variation around the mean tree height.
@export_range(0.0, 0.5, 0.01) var forest_height_variation := 0.1
@export_range(0.5, 20.0, 0.1) var forest_crown_width_min := 0.8
@export_range(0.5, 20.0, 0.1) var forest_crown_width_max := 5.5
var _forest_ground: MeshInstance3D

@onready var grid_manager = get_node_or_null("../GridManager") as GridManager

@export_group("Obstacle Configuration")
@export var spawn_count: int = 8
@export var spawn_interval: float = 0.0
@export var min_obstacle_scale: float = 0.4
@export var max_obstacle_scale: float = 1.0
@export var drone_clearance: float = 2.5
@export var spawn_safe_radius: float = 3.5

@export_group("Spawn Area")
@export var spawn_box_size: Vector3 = Vector3(30, 30, 30)
@export var spawn_center: Vector3 = Vector3(15, 15, 15)

@export_group("Scenes (Assign at least one)")
@export var ground_static_scene: PackedScene
@export var ground_moving_scene: PackedScene
@export var flying_static_scene: PackedScene
@export var flying_moving_scene: PackedScene

var rng = RandomNumberGenerator.new()
var placed_obstacles: Array[Node3D] = []
var shared_arena: Dictionary = {}
var _shared_root: Node3D
var _spawn_generation := 0
var _forest_episode := 0
var domain_map: Dictionary = {}
var domain_geometry_record: Dictionary = {}

func reset_forest_sequence(seed_value: int) -> void:
	forest_seed = seed_value
	_forest_episode = 0
	wildlife_episode = 0

func _ready() -> void:
	if grid_manager:
		spawn_box_size = Vector3(grid_manager.grid_size) * grid_manager.cell_size
		spawn_center = spawn_box_size * 0.5
	rng.randomize()
	spawn_all_obstacles()

func spawn_all_obstacles() -> void:
	encounter_record.clear()
	_spawn_static_obstacles()
	if moving_wildlife and shared_arena.is_empty():
		_spawn_wildlife()
	if moving_encounters != "off" and shared_arena.is_empty():
		_spawn_encounters()
	wildlife_episode += 1

func _spawn_static_obstacles() -> void:
	_spawn_generation += 1
	var generation := _spawn_generation
	if not shared_arena.is_empty():
		if not _shared_root:
			_shared_root = Node3D.new()
			_shared_root.name = "SharedArena"
			add_child(_shared_root)
			SharedArena.build(_shared_root, shared_arena)
		for box in _shared_root.get_children():
			if box.is_in_group("obstacles"):
				if not placed_obstacles.has(box):
					placed_obstacles.append(box)
				if grid_manager:
					grid_manager.register_obstacle(box)
		return
	if training_map == "forest":
		_spawn_forest()
		return
	_remove_forest_ground()
	if spawn_count <= 0:
		return
	# Verify at least one scene is assigned
	if not _has_any_valid_scene():
		push_error("ObstacleSpawner: No PackedScenes assigned! Please assign at least one obstacle scene in the Inspector.")
		return

	for i in range(spawn_count):
		_spawn_single_obstacle_guaranteed()
		if spawn_interval > 0 and i + 1 < spawn_count:
			await get_tree().create_timer(spawn_interval).timeout
			if generation != _spawn_generation or not is_inside_tree():
				return

func _remove_forest_ground() -> void:
	if is_instance_valid(_forest_ground):
		_forest_ground.queue_free()
		_forest_ground = null

func _spawn_forest() -> void:
	domain_geometry_record.clear()
	_remove_forest_ground()
	if DisplayServer.get_name() != "headless":
		_forest_ground = MeshInstance3D.new()
		var plane := PlaneMesh.new()
		plane.size = Vector2(spawn_box_size.x, spawn_box_size.z)
		var material := StandardMaterial3D.new()
		material.albedo_color = Color(0.22, 0.29, 0.12)
		plane.material = material
		_forest_ground.mesh = plane
		_forest_ground.position = Vector3(spawn_box_size.x * 0.5, 0.02, spawn_box_size.z * 0.5)
		add_child(_forest_ground)
	var forest_rng := RandomNumberGenerator.new()
	forest_rng.seed = hash("%d:%d" % [forest_seed, 0 if repeat_forest_layout else _forest_episode]) if randomize_forest_each_episode else forest_seed
	_forest_episode += 1
	if randomize_forest_each_episode or not domain_map.is_empty():
		var count := forest_rng.randi_range(mini(forest_tree_count_min, forest_tree_count_max), maxi(forest_tree_count_min, forest_tree_count_max))
		if not domain_map.is_empty():
			count = maxi(1, roundi(count * float(domain_map.count_scale)))
		var cluster_centers: Array[Vector2] = []
		if not domain_map.is_empty():
			for cluster in range(3):
				cluster_centers.append(Vector2(forest_rng.randf_range(0.15, 0.85) * spawn_box_size.x, forest_rng.randf_range(0.15, 0.85) * spawn_box_size.z))
		var placed: Array[Vector2] = []
		var radii: Array[float] = []
		for i in range(count):
			var width := forest_rng.randf_range(minf(forest_crown_width_min, forest_crown_width_max), maxf(forest_crown_width_min, forest_crown_width_max))
			if not domain_map.is_empty():
				width *= float(domain_map.width_scale)
			var radius := width * 0.5
			for attempt in range(100):
				var point := Vector2(forest_rng.randf_range(radius, spawn_box_size.x - radius), forest_rng.randf_range(radius, spawn_box_size.z - radius))
				if not domain_map.is_empty() and forest_rng.randf() < float(domain_map.cluster_fraction):
					var center: Vector2 = cluster_centers[forest_rng.randi_range(0, cluster_centers.size() - 1)]
					point = (center + Vector2(forest_rng.randfn(), forest_rng.randfn()) * 3.0).clamp(Vector2.ONE * radius, Vector2(spawn_box_size.x - radius, spawn_box_size.z - radius))
				# Reserve a continuous passage in corridor families. Irregular
				# families cut a seeded, wavy boundary from the forest footprint.
				var family := str(domain_map.get("family", "forest"))
				if family == "corridor" and absf(point.y - spawn_box_size.z * 0.5) < float(domain_map.corridor_half_width) + radius:
					continue
				if family == "irregular":
					var inset := spawn_box_size.z * (0.08 + 0.06 * sin(point.x * 0.45))
					if point.y > spawn_box_size.z - inset - radius:
						continue
				if point.distance_to(Vector2(1.5, 1.5)) <= spawn_safe_radius + radius:
					continue
				var clear := true
				for j in range(placed.size()):
					if point.distance_to(placed[j]) < radius + radii[j]:
						clear = false
						break
				if not clear:
					continue
				var height := spawn_box_size.y * forest_rng.randf_range(minf(forest_random_height_min, forest_random_height_max), maxf(forest_random_height_min, forest_random_height_max))
				if not domain_map.is_empty():
					height = minf(spawn_box_size.y, height * float(domain_map.height_scale))
				_add_forest_tree(point.x, point.y, height, width, forest_rng.randf())
				placed.append(point)
				radii.append(radius)
				break
		if not domain_map.is_empty():
			_add_domain_terrain(forest_rng, int(domain_map.terrain_patches))
			domain_geometry_record = {
				"family": domain_map.get("family", "forest"),
				"requested_trees": count, "placed_trees": placed.size(),
				"tree_placement_failures": count - placed.size(),
				"requested_terrain_patches": int(domain_map.terrain_patches),
				"placed_terrain_patches": maxi(0, placed_obstacles.size() - placed.size()),
				"terrain_placement_failures": maxi(0, int(domain_map.terrain_patches) - (placed_obstacles.size() - placed.size())),
				"corridor_half_width": domain_map.get("corridor_half_width", 0.0),
				"extent": [spawn_box_size.x, spawn_box_size.y, spawn_box_size.z]
			}
		return
	var x := forest_spacing * 0.5
	while x < spawn_box_size.x:
		var z := forest_spacing * 0.5
		while z < spawn_box_size.z:
			var px := clampf(x + forest_rng.randf_range(-0.25, 0.25) * forest_spacing, 1.5, spawn_box_size.x - 1.5)
			var pz := clampf(z + forest_rng.randf_range(-0.25, 0.25) * forest_spacing, 1.5, spawn_box_size.z - 1.5)
			# Leave a clear launch area near the origin.
			if Vector2(px - 1.5, pz - 1.5).length() > spawn_safe_radius + 1.5:
				var map_height := spawn_box_size.y
				var height := clampf(
					map_height * forest_height_fraction * forest_rng.randf_range(1.0 - forest_height_variation, 1.0 + forest_height_variation),
					0.1, map_height
				)
				var width := forest_rng.randf_range(
					minf(forest_crown_width_min, forest_crown_width_max),
					maxf(forest_crown_width_min, forest_crown_width_max)
				)
				_add_forest_tree(px, pz, height, width, forest_rng.randf())
			z += forest_spacing
		x += forest_spacing

# Low terrain patches vary traversable geometry inside the fixed policy grid.
func _add_domain_terrain(random: RandomNumberGenerator, count: int) -> void:
	if not grid_manager:
		return
	var size: Vector3i = grid_manager.grid_size
	var cell: float = grid_manager.cell_size
	for patch in range(count):
		var width := random.randi_range(2, 5)
		var length := random.randi_range(2, 5)
		var height := random.randi_range(1, 3)
		for attempt in range(40):
			if size.x < width + 2 or size.z < length + 2 or size.y < height + 1:
				return
			var x := random.randi_range(1, size.x - width - 1)
			var z := random.randi_range(1, size.z - length - 1)
			if domain_map.get("family", "") == "corridor" and absf((z + length * 0.5) * cell - spawn_box_size.z * 0.5) < float(domain_map.corridor_half_width) + length * cell * 0.5:
				continue
			if Vector2(x, z).distance_to(Vector2(1.5, 1.5)) < spawn_safe_radius + maxf(width, length):
				continue
			var clear := true
			for dx in range(width):
				for dz in range(length):
					for y in range(height):
						if not grid_manager.is_cell_strictly_free(Vector3i(x + dx, y, z + dz)):
							clear = false
			if not clear:
				continue
			var body := StaticBody3D.new()
			body.name = "TerrainPatch"
			body.collision_layer = 2
			body.collision_mask = 1
			body.position = Vector3(x + width * 0.5, height * 0.5, z + length * 0.5) * cell
			var dimensions := Vector3(width, height, length) * cell
			if DisplayServer.get_name() != "headless":
				var mesh := MeshInstance3D.new()
				var box_mesh := BoxMesh.new()
				box_mesh.size = dimensions
				mesh.mesh = box_mesh
				body.add_child(mesh)
			var collision := CollisionShape3D.new()
			var box := BoxShape3D.new()
			box.size = dimensions
			collision.shape = box
			body.add_child(collision)
			body.add_to_group("obstacles")
			add_child(body)
			placed_obstacles.append(body)
			grid_manager.register_obstacle(body)
			break

func _add_forest_tree(px: float, pz: float, height: float, width: float, variant: float) -> void:
	var tree := ForestTree.create(height, width, variant)
	tree.position = Vector3(px, 0, pz)
	tree.set_meta("wildlife_tree_height", height)
	tree.set_meta("wildlife_trunk_radius", width * 0.075)
	tree.add_to_group("obstacles")
	add_child(tree)
	placed_obstacles.append(tree)
	if grid_manager:
		grid_manager.register_obstacle(tree)

func _spawn_encounters() -> void:
	# Separate random stream keeps the map and wildlife identical across modes.
	var random := RandomNumberGenerator.new()
	random.seed = hash("%d:encounters:%d" % [forest_seed, wildlife_episode])
	var count := 4 if moving_encounters == "crossing" else random.randi_range(2, 6)
	var placed := 0
	if not grid_manager:
		return
	for i in range(count):
		for attempt in range(400):
			var along_x := random.randf() < 0.5
			var axis := Vector3.RIGHT if along_x else Vector3.BACK
			var amplitude := random.randf_range(2.0, 4.0)
			var dimensions := Vector3(random.randf_range(0.5, 1.2), random.randf_range(0.5, 1.2), random.randf_range(0.5, 1.2))
			# Crossing lanes span the central flight volume, with varied height and offset.
			var center := Vector3(
				random.randf_range(amplitude + 1.5, spawn_box_size.x - amplitude - 1.5),
				random.randf_range(2.0, maxf(2.0, spawn_box_size.y - 2.0)),
				random.randf_range(amplitude + 1.5, spawn_box_size.z - amplitude - 1.5))
			if moving_encounters == "crossing":
				if attempt < 100:
					center.y = random.randf_range(2.0, minf(10.0, spawn_box_size.y - 1.5))
				elif attempt < 250:
					center.y = random.randf_range(2.0, spawn_box_size.y - 1.5)
				else:
					center.y = spawn_box_size.y - 1.5
			var clear := true
			# Conservative static/other-lane clearance throughout the entire path.
			for sample in range(9):
				var point := center + axis * amplitude * (float(sample) / 4.0 - 1.0)
				for offset in [Vector3.ZERO, Vector3.UP, Vector3.DOWN, Vector3.LEFT, Vector3.RIGHT, Vector3.FORWARD, Vector3.BACK]:
					var cell: Vector3i = grid_manager.world_to_grid(point + offset)
					if not grid_manager.is_cell_strictly_free(cell):
						clear = false
						break
				if not clear:
					break
			if not clear:
				continue
			var body = MovingBox.new()
			body.name = "MovingBox%d" % i
			body.setup(center, axis, amplitude, random.randf_range(1.0, 4.0), random.randf_range(0.0, TAU), dimensions, moving_encounters == "mixed" and i % 2 == 1)
			add_child(body)
			body.voxel_grid = grid_manager
			grid_manager.update_dynamic_obstacle(body)
			placed_obstacles.append(body)
			placed += 1
			break
	encounter_record = {"requested_moving_boxes": count, "placed_moving_boxes": placed}

## Candidate hover points lie on a future mover path. The swarm still applies
## its normal static, dynamic and inter-drone spawn clearance checks.
func encounter_spawn_candidates() -> Array[Vector3]:
	var candidates: Array[Vector3] = []
	if moving_encounters != "crossing":
		return candidates
	for body in placed_obstacles:
		if body.get_script() != MovingBox:
			continue
		for future in [1.0, 1.5, 2.0, 2.5, 3.0]:
			var angle: float = body.phase + (body.elapsed + future) * body.angular_speed
			var point: Vector3 = body.center + body.axis * body.amplitude * sin(angle)
			if point.distance_to(body.position) > 1.5:
				candidates.append(point)
	return candidates

func _spawn_wildlife() -> void:
	var random := RandomNumberGenerator.new()
	random.seed = hash("%d:wildlife:%d" % [forest_seed, wildlife_episode])
	var trees: Array[Node3D] = []
	for body in placed_obstacles:
		if body.has_meta("wildlife_tree_height"):
			trees.append(body)
	# Standard maps have no forest trees. Add climb hosts when wildlife is enabled.
	for i in range(maxi(0, squirrels - trees.size())):
		for attempt in range(100):
			var point := Vector2(random.randf_range(2.0, spawn_box_size.x - 2.0), random.randf_range(2.0, spawn_box_size.z - 2.0))
			if point.distance_to(Vector2(1.5, 1.5)) < spawn_safe_radius + 2.0:
				continue
			var clear := true
			for body in placed_obstacles:
				if Vector2(body.position.x, body.position.z).distance_to(point) < 3.0:
					clear = false
					break
			if not clear:
				continue
			_add_forest_tree(point.x, point.y, minf(7.0, spawn_box_size.y * 0.6), 2.0, random.randf())
			trees.append(placed_obstacles.back())
			break
	var climb_trees := trees.duplicate()
	for i in range(squirrels):
		if climb_trees.is_empty():
			break
		var tree: Node3D = climb_trees.pop_at(random.randi_range(0, climb_trees.size() - 1))
		var anchor := tree.position + Vector3(float(tree.get_meta("wildlife_trunk_radius")), 0, 0)
		_add_wildlife("squirrel", anchor, random.randf() * TAU, float(tree.get_meta("wildlife_tree_height")) * 0.58)
	for kind in ["bird", "deer"]:
		var count: int = birds if kind == "bird" else deer
		for i in range(count):
			# Keep the entire circular path away from the launch corner.
			var anchor := Vector3.ZERO
			for attempt in range(80):
				var candidate := Vector3(random.randf_range(1.0, spawn_box_size.x - 1.0),
					random.randf_range(3.0, maxf(3.0, spawn_box_size.y - 2.0)) if kind == "bird" else 0.95,
					random.randf_range(1.0, spawn_box_size.z - 1.0))
				if Vector2(candidate.x, candidate.z).distance_to(Vector2(1.5, 1.5)) < spawn_safe_radius + 5.0:
					continue
				var clear := true
				for tree in trees:
					if Vector2(candidate.x, candidate.z).distance_to(Vector2(tree.position.x, tree.position.z)) < 4.5:
						clear = false
						break
				if clear:
					anchor = candidate
					break
			if anchor != Vector3.ZERO:
				_add_wildlife(kind, anchor, random.randf() * TAU, 1.0)

func _add_wildlife(kind: String, anchor: Vector3, phase: float, top: float) -> void:
	var animal = Wildlife.new()
	animal.name = kind.capitalize()
	animal.setup(kind, anchor, phase, spawn_box_size, top)
	add_child(animal)
	animal.set_voxel_grid(grid_manager)
	placed_obstacles.append(animal)
	# Dynamic bodies are sensed through the obstacles group and never baked into the static grid.

func _spawn_single_obstacle_guaranteed() -> void:
	var is_flying = rng.randf() < 0.5
	var is_moving = rng.randf() < 0.0
	
	var obstacle: Node3D = _get_scene_instance(is_flying, is_moving)
	if obstacle == null:
		return

	var category = ObstacleTag.ObstacleCategory.STATIC_STRUCTURE
	var pattern = MovingObstacle.Pattern.LINEAR_PATROL
	var move_speed: float = 1.0

	# Configure Archetypes
	if is_flying:
		if is_moving:
			if rng.randf() < 0.5:
				category = ObstacleTag.ObstacleCategory.DRONE_UAV
				pattern = MovingObstacle.Pattern.ROGUE_DRONE
				move_speed = rng.randf_range(3.0, 5.5)
			else:
				category = ObstacleTag.ObstacleCategory.BIRD_WILDLIFE
				pattern = MovingObstacle.Pattern.BIRD_SOARING
				move_speed = rng.randf_range(2.0, 4.0)
		else:
			category = ObstacleTag.ObstacleCategory.STATIC_STRUCTURE
	else:
		if is_moving:
			var roll = rng.randf()
			if roll < 0.35:
				category = ObstacleTag.ObstacleCategory.PEDESTRIAN
				pattern = MovingObstacle.Pattern.HUMAN_PEDESTRIAN
				move_speed = rng.randf_range(1.0, 1.8)
			elif roll < 0.70:
				category = ObstacleTag.ObstacleCategory.GROUND_VEHICLE
				pattern = MovingObstacle.Pattern.CAR_TRAFFIC
				move_speed = rng.randf_range(3.5, 6.0)
			else:
				category = ObstacleTag.ObstacleCategory.AGV_ROBOT
				pattern = MovingObstacle.Pattern.AGV_GRID
				move_speed = rng.randf_range(1.5, 2.5)
		else:
			category = ObstacleTag.ObstacleCategory.STATIC_STRUCTURE

	var scale_factor = rng.randf_range(min_obstacle_scale, max_obstacle_scale)
	scale_obstacle_children(obstacle, scale_factor)
	setup_obstacle_collision(obstacle)

	# Position with progressive clearance fallback
	var valid_pos = _find_valid_position_with_retry(is_flying, scale_factor)
	if valid_pos == Vector3.INF:
		obstacle.queue_free()
		push_warning("ObstacleSpawner: Map is too full to place obstacle #%d. Consider reducing clearance or obstacle sizes." % (placed_obstacles.size() + 1))
		return

	obstacle.position = valid_pos
	obstacle.add_to_group("obstacles")
	add_child(obstacle)
	placed_obstacles.append(obstacle)

	# 1. Attach SLAM Perception Tag
	var slam_tag = ObstacleTag.new()
	slam_tag.name = "ObstacleTag"
	slam_tag.category = category
	slam_tag.confidence = rng.randf_range(0.88, 0.99)
	slam_tag.bounding_radius = scale_factor * 1.5
	obstacle.add_child(slam_tag)

	# 2. Attach Movement Logic
	if is_moving:
		var mover = MovingObstacle.new()
		mover.name = "MovingObstacle"
		mover.pattern = pattern
		mover.base_speed = move_speed
		mover.bounds_min = Vector3(1.5, 0.5, 1.5)
		mover.bounds_max = spawn_box_size - Vector3(1.5, 1.5, 1.5)
		obstacle.add_child(mover)
	else:
		if grid_manager != null and grid_manager.has_method("register_obstacle"):
			grid_manager.register_obstacle(obstacle)

## Handles scene fallbacks so missing inspector slots don't break spawning
func _get_scene_instance(is_flying: bool, is_moving: bool) -> Node3D:
	var scene: PackedScene = null

	if is_flying:
		if is_moving and flying_moving_scene:
			scene = flying_moving_scene
		elif flying_static_scene:
			scene = flying_static_scene
		elif ground_moving_scene:
			scene = ground_moving_scene
		elif ground_static_scene:
			scene = ground_static_scene
	else:
		if is_moving and ground_moving_scene:
			scene = ground_moving_scene
		elif ground_static_scene:
			scene = ground_static_scene
		elif flying_moving_scene:
			scene = flying_moving_scene
		elif flying_static_scene:
			scene = flying_static_scene

	if scene != null:
		return scene.instantiate() as Node3D
	return null

func _has_any_valid_scene() -> bool:
	return ground_static_scene != null or ground_moving_scene != null or flying_static_scene != null or flying_moving_scene != null

## Tries strict clearance first, then relaxes clearance if map is dense
func _find_valid_position_with_retry(is_flying: bool, scale_factor: float) -> Vector3:
	var clearance_attempts = [drone_clearance, drone_clearance * 0.7, drone_clearance * 0.4]
	for clearance in clearance_attempts:
		var pos = _find_valid_obstacle_position(is_flying, scale_factor, clearance)
		if pos != Vector3.INF:
			return pos
	return Vector3.INF

func _find_valid_obstacle_position(is_flying: bool, scale_factor: float, clearance: float) -> Vector3:
	var max_attempts = 200
	var approx_radius = scale_factor * 1.2
	var required_dist = approx_radius + clearance

	var min_x = clearance
	var max_x = spawn_box_size.x - clearance
	var min_z = clearance
	var max_z = spawn_box_size.z - clearance
	var nfz_nodes = _get_nfz_nodes()

	for _attempt in range(max_attempts):
		var spawn_x = rng.randf_range(min_x, max_x)
		var spawn_z = rng.randf_range(min_z, max_z)
		var spawn_y: float = rng.randf_range(1.5, spawn_box_size.y - 1.5) if is_flying else 0.5

		var candidate_pos = Vector3(spawn_x, spawn_y, spawn_z)

		# Drone safe zone check (origin corner / center)
		if candidate_pos.distance_to(Vector3(1.5, 1.5, 1.5)) < (spawn_safe_radius + approx_radius):
			continue

		# Existing obstacle clearance
		var overlaps = false
		for existing in placed_obstacles:
			if is_instance_valid(existing) and candidate_pos.distance_to(existing.global_position) < required_dist:
				overlaps = true
				break
		if overlaps:
			continue

		# NFZ clearance
		var overlaps_nfz = false
		for zone in nfz_nodes:
			if _is_point_near_nfz(candidate_pos, zone, required_dist):
				overlaps_nfz = true
				break
		if overlaps_nfz:
			continue

		return candidate_pos

	return Vector3.INF

func _is_point_near_nfz(point: Vector3, zone: Node, margin: float) -> bool:
	if not ("polygon" in zone and "min_altitude" in zone and "max_altitude" in zone):
		return false
	if point.y < (zone.min_altitude - margin) or point.y > (zone.max_altitude + margin):
		return false

	var points_array = zone.polygon
	if points_array.size() == 0:
		return false

	if zone.has_method("contains_position") and zone.contains_position(point):
		return true

	var p2d = Vector2(point.x, point.z)
	var margin_sq = margin * margin
	var n = points_array.size()
	for i in range(n):
		var a = points_array[i]
		var b = points_array[(i + 1) % n]
		var ab = b - a
		var ap = p2d - a
		var l2 = ab.length_squared()
		var t = clampf(ap.dot(ab) / maxf(l2, 0.0001), 0.0, 1.0)
		var closest = a + (ab * t)
		if p2d.distance_squared_to(closest) <= margin_sq:
			return true

	return false

func _get_nfz_nodes() -> Array:
	var found: Array = []
	var root = get_tree().current_scene
	if root:
		_find_nfz_recursive(root, found)
	return found

func _find_nfz_recursive(node: Node, found: Array) -> void:
	if node is NoFlyZone:
		found.append(node)
	for child in node.get_children():
		_find_nfz_recursive(child, found)

func reset_obstacles() -> void:
	# Leave shared geometry and obstacles owned by other scenes alone.
	if shared_arena.is_empty():
		for obstacle in placed_obstacles:
			if not is_instance_valid(obstacle):
				continue
			if obstacle.get_parent() == self:
				remove_child(obstacle)
				obstacle.queue_free()
	placed_obstacles.clear()
	spawn_all_obstacles()


func setup_obstacle_collision(obstacle: Node3D) -> void:
	if obstacle is CollisionObject3D:
		obstacle.collision_layer = 0
		obstacle.collision_mask = 0
		obstacle.set_collision_layer_value(2, true) # Layer 2: Obstacles
		obstacle.set_collision_mask_value(1, true)  # Layer 1: Drones
	for child in obstacle.get_children():
		if child is CollisionObject3D:
			child.collision_layer = 0
			child.collision_mask = 0
			child.set_collision_layer_value(2, true)
			child.set_collision_mask_value(1, true)

func scale_obstacle_children(obstacle: Node3D, scale_factor: float) -> void:
	var scale_vec = Vector3.ONE * scale_factor
	for child in obstacle.get_children():
		if child is MeshInstance3D or child is CollisionShape3D:
			child.scale = scale_vec
