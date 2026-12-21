extends SceneTree

const RouteMission = preload("res://scripts/missions/route_mission.gd")

class Sensor extends Node3D:
	var sensor_heading := Vector3.RIGHT

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var grid := GridManager.new()
	root.add_child(grid)
	var drones: Array = []
	for i in range(3):
		var drone := Node3D.new()
		var sensor := Sensor.new()
		sensor.name = "Navigator"
		drone.add_child(sensor)
		root.add_child(drone)
		drones.append(drone)
	var mission := RouteMission.new()
	assert(mission.reset("following", 42, grid, drones))
	var start: Vector3 = mission.route_start
	assert(mission.reset("following", 42, grid, drones) and mission.route_start == start)
	drones[0].global_position = mission.frame - Vector3.RIGHT * 3
	drones[0].get_node("Navigator").sensor_heading = Vector3.RIGHT
	for i in range(1, drones.size()):
		drones[i].global_position = Vector3(-100, -100, -100)
	mission.advance(0.1, grid, drones)
	assert(mission.observations[0][6] == 1 and mission.take_credit(0) > 0)
	assert(mission.take_credit(0) == 0)
	var occluder := grid.world_to_grid(mission.frame - Vector3.RIGHT)
	grid.blocked_cells[occluder] = true
	mission.advance(0.1, grid, drones)
	assert(mission.observations[0][6] == 0 and mission.observations[0][8] == 1)
	grid.blocked_cells.erase(occluder)
	mission.advance(0.1, grid, drones)
	assert(mission.reacquisitions > 0)
	drones[0].global_position = Vector3(-100, -100, -100)
	mission.advance(13.0, grid, drones)
	assert(mission.failed and mission.longest_loss > 12)
	assert(mission.reset("formation", 42, grid, drones))
	for _i in range(90):
		for i in range(3):
			drones[i].global_position = mission.frame + mission.slots[i]
		mission.advance(0.1, grid, drones)
	assert(mission.succeeded and not mission.failed and mission.worst_error < 0.75)
	assert(mission.min_separation > 1)
	print("Passed route mission reset, visibility, loss, credit and formation dwell checks.")
	quit()
