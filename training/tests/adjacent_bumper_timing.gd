extends SceneTree

var scene
var swarm
var captures := []

class Capture extends Node:
	var fixture
	func _physics_process(_delta: float) -> void:
		if fixture.watching:
			fixture.captures.append([Engine.get_physics_frames(), fixture.swarm.swarm_failed,
				fixture.swarm.collision_event.duplicate(true)])

var watching := false

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	scene = preload("res://scenes/swarm_test.tscn").instantiate()
	scene.get_node("Obstacles").spawn_count = 0
	scene.get_node("NoFlyZoneManager").num_zones = 0
	root.add_child(scene)
	current_scene = scene
	swarm = scene.get_node("Swarm Controller")
	await physics_frame
	await physics_frame
	scene.get_node("Sync").set_physics_process(false)
	scene.get_node("Sync").macro_actions = true
	scene.get_node("Sync").action_repeat = 1
	Engine.physics_ticks_per_second = 240
	Engine.time_scale = 4
	scene.configure_training({"mission":"coverage", "sensor_shape":"legacy", "action_mode":"adjacent26", "scenario":"open"})
	await physics_frame
	for drone in swarm.drones:
		drone.get_node("AIController3D").reset()
	await physics_frame
	await physics_frame
	for i in range(3):
		swarm.drones[i].reset_flight_state([Vector3(5.5, 5.5, 5.5), Vector3(7.5, 5.5, 5.5), Vector3(20.5, 20.5, 20.5)][i])
	swarm._collision_positions.clear()
	await physics_frame
	await physics_frame
	var monitor := Capture.new()
	monitor.fixture = self
	monitor.process_physics_priority = 100
	scene.add_child(monitor)
	var a = swarm.drones[0].get_node("AIController3D")
	var b = swarm.drones[1].get_node("AIController3D")
	a.set_action({"flight_waypoint": 0})
	b.set_action({"flight_waypoint": 6})
	watching = true
	await physics_frame
	await physics_frame
	watching = false
	print("bumper captures ", captures, " event ", swarm.collision_event, " reason ", swarm.last_failure_reason)
	assert(captures.size() >= 2 and not captures[0][1] and captures[1][1])
	assert(swarm.swarm_failed)
	assert(swarm.collision_event.get("source") in ["bumper-area", "bumper-body"])
	assert(a.hit_teammate and b.hit_teammate)
	var info: Dictionary = a.get_terminal_info()
	assert(info.hit_teammate and not info.is_success)
	var recorded: Dictionary = info.collision_event
	swarm.reset_environment()
	assert(not recorded.is_empty() and swarm.collision_event.is_empty())
	print("Passed bumper callback timing and terminal reset")
	quit()
