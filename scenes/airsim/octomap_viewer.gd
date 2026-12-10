extends Node3D

const Bridge = preload("res://scripts/airsim/swarm_bridge.gd")
const SharedArena = preload("res://scripts/airsim/shared_arena.gd")
const AIRFRAME = preload("res://assets/models/drone.obj")
const DEMO_SPEED := 2.6
const OPEN_LOOP_SIZE := 5.0
const OPEN_LOOP_SPACING := 8.0

@export_range(1, 256) var drone_count := 3
@export var bridge_url := Bridge.DEFAULT_URL
@onready var readout := $HUD/Readout
@onready var bridge := Bridge.new()
var drones: Array[Node3D] = []
var spawns: Array[Vector3] = []
var routes: Array[PackedVector3Array] = []
var targets: Array[Vector3] = []
var headings: Array[Vector3] = []
var waypoint_indices: Array[int] = []
var demo_running := false


func _ready() -> void:
	var options := Bridge.launch_options()
	drone_count = int(options.get("drones", drone_count))
	var width := ceili(sqrt(drone_count))
	var middle := 4 + ((width - 1) * OPEN_LOOP_SPACING + OPEN_LOOP_SIZE) * 0.5
	var center := Vector3(middle, 3, middle)
	var camera_distance := maxf(26.0, width * 9.0)
	if options.get("shared_arena", false):
		var layout := SharedArena.read_layout()
		if layout.is_empty():
			readout.get_node("Status").text = "Shared arena layout missing"
			set_process(false)
			return
		var arena := Node3D.new()
		arena.name = "SharedArena"
		add_child(arena)
		SharedArena.build(arena, layout)
		$Floor.hide()
		bridge.arena_fingerprint = layout["fingerprint"]
		var loops := SharedArena.demo_routes(layout, drone_count)
		if loops.size() < drone_count:
			push_warning("Shared arena has room for %d test routes; requested %d." % [loops.size(), drone_count])
		for index in range(loops.size()):
			_add_drone(index, loops[index])
		center = Vector3(15, 5, 15)
		camera_distance = 36.0
	else:
		for index in range(drone_count):
			var location := Vector3(4 + (index % width) * OPEN_LOOP_SPACING, 4,
				4 + floori(float(index) / width) * OPEN_LOOP_SPACING)
			_add_drone(index, PackedVector3Array([location, location + Vector3.RIGHT * OPEN_LOOP_SIZE,
				location + Vector3(OPEN_LOOP_SIZE, 0, OPEN_LOOP_SIZE), location + Vector3.BACK * OPEN_LOOP_SIZE]))
		if DisplayServer.get_name() != "headless":
			var plane := $Floor.mesh.duplicate() as PlaneMesh
			var edge := maxf(30.0, middle * 2.0)
			plane.size = Vector2.ONE * edge
			$Floor.mesh = plane
			$Floor.position = Vector3(edge * 0.5, 0, edge * 0.5)
	$OverviewCamera.position = center + Vector3(0.7, 1.0, 0.9) * camera_distance
	$OverviewCamera.look_at(center)
	bridge.endpoint = options.get("url", bridge_url)
	bridge.roster_source = _roster
	add_child(bridge)
	readout.get_node("Motion").toggled.connect(_set_demo)
	readout.get_node("Free").toggled.connect(bridge.show_free_voxels)
	if DisplayServer.get_name() == "headless":
		$Floor.mesh = null


func _add_drone(index: int, route: PackedVector3Array) -> void:
	var marker := Node3D.new()
	marker.name = "Drone_%d" % index
	marker.position = route[0]
	$Drones.add_child(marker)
	var heading := (route[1] - marker.position).normalized()
	marker.look_at(marker.position + heading)
	if DisplayServer.get_name() != "headless":
		var color := Color.from_hsv(fmod(index * 0.382, 1.0), 0.63, 1.0)
		var shape := MeshInstance3D.new()
		shape.mesh = AIRFRAME
		shape.scale = Vector3.ONE * 0.18
		var material := StandardMaterial3D.new()
		material.albedo_color = color
		shape.material_override = material
		marker.add_child(shape)
		var label := Label3D.new()
		label.text = marker.name
		label.position.y = 1.4
		label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
		label.font_size = 38
		label.modulate = color
		marker.add_child(label)
	drones.append(marker)
	spawns.append(route[0])
	routes.append(route)
	targets.append(route[1])
	headings.append(heading)
	waypoint_indices.append(1)


func _unhandled_key_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo and event.keycode == KEY_M:
		var motion := readout.get_node("Motion") as Button
		motion.button_pressed = not motion.button_pressed


func _set_demo(enabled: bool) -> void:
	demo_running = enabled


func _physics_process(delta: float) -> void:
	if not demo_running:
		return
	for index in range(drones.size()):
		var marker := drones[index]
		if marker.position.distance_squared_to(targets[index]) < 0.001:
			waypoint_indices[index] = (waypoint_indices[index] + 1) % routes[index].size()
			targets[index] = routes[index][waypoint_indices[index]]
		var direction := (targets[index] - marker.position).normalized()
		if not direction.is_zero_approx():
			headings[index] = direction
			marker.look_at(marker.position + direction)
			marker.position = marker.position.move_toward(targets[index], delta * DEMO_SPEED)


func _roster() -> Array:
	var rows: Array = []
	for index in range(drones.size()):
		var target = targets[index] if demo_running else null
		rows.append(Bridge.make_vehicle(drones[index].name, drones[index].global_position, headings[index], target))
	return rows


func _process(_delta: float) -> void:
	var occupied := 0
	var free := 0
	for layer in bridge.maps.values():
		occupied += layer.occupied_count
		free += layer.free_count
	readout.get_node("Status").text = "%s | Godot: %d" % [bridge.status, drones.size()]
	readout.get_node("Occupied").text = "Occupied: %d" % occupied
	readout.get_node("FreeCount").text = "Free: %d" % free
