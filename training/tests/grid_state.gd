extends SceneTree

const Heat = preload("res://scripts/missions/patrol_heat.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	if "--benchmark" in OS.get_cmdline_user_args():
		_benchmark_heat()
		await _benchmark_frontiers()
		quit()
		return
	_check_heat()
	_check_shared_heat_credit()
	_check_revisits()
	_check_occupancy()
	print("Passed patrol heat integration, shared heat credit and overlapping grid occupancy.")
	quit()

func _benchmark_heat() -> void:
	const COUNT := 18000
	const DECAY := 180.0
	var heat = Heat.new()
	for i in range(COUNT):
		heat.add_heat(Vector3i(i, 0, 0), 0.3 + float(i % 11) * 0.05, DECAY)
	var started := Time.get_ticks_usec()
	for i in range(1200):
		heat.advance(1.0 / 60.0, DECAY, 27000)
	print("Heat update: %d us | heat %.6f%% | score integral %.6f" % [
		Time.get_ticks_usec() - started, heat.heat_percent, heat.score_integral,
	])

func _benchmark_frontiers() -> void:
	var grid := GridManager.new()
	grid.mission = "patrol"
	grid.show_boundary_lines = false
	root.add_child(grid)
	grid.set_physics_process(false)
	var observers := [Vector3(12.5, 15.5, 10.5), Vector3(3.5, 20.5, 7.5), Vector3(17.5, 9.5, 11.5)]
	var checksum := Vector3.ZERO
	var lookup_usec := 0
	for i in range(120):
		await physics_frame
		var started := Time.get_ticks_usec()
		for observer in observers:
			for point in grid.get_frontier_centroids(3, observer):
				checksum += point
		lookup_usec += Time.get_ticks_usec() - started
	print("Three-drone frontier lookup: %d us over 120 physics frames | checksum %s" % [
		lookup_usec, checksum,
	])
	grid.queue_free()

func _check_heat() -> void:
	const DECAY := 10.0
	var heat = Heat.new()
	heat.add_heat(Vector3i.ZERO, 0.2, DECAY)
	heat.add_heat(Vector3i.ONE, 0.8, DECAY)
	heat.advance(1.0, DECAY, 4)
	assert(is_equal_approx(heat.total_heat, 0.8))
	assert(is_equal_approx(heat.score_integral, 0.225))
	# Strengthening the earliest cell and deleting another must not leave ghost heat.
	heat.add_heat(Vector3i.ZERO, 0.9, DECAY)
	heat.forget_cell(Vector3i.ONE, DECAY)
	heat.add_heat(Vector3i.UP, 0.3, DECAY)
	heat.advance(5.0, DECAY, 4)
	assert(heat.cells.size() == 1 and heat.cells.has(Vector3i.ZERO))
	assert(is_equal_approx(heat.total_heat, 0.4))
	assert(is_equal_approx(heat.score_integral, 1.15))
	assert(is_equal_approx(heat.mean_cold_percent(), 100.0 * (1.0 - 10.0 / 24.0)))
	heat.advance(4.0, DECAY, 4)
	assert(heat.cells.is_empty() and heat.heat_percent == 0.0)
	assert(is_equal_approx(heat.score_integral, 1.35))

func _check_shared_heat_credit() -> void:
	const DECAY := 10.0
	for ids in [[0, 1], [1, 0]]:
		var heat := Heat.new()
		heat.begin_sensor_sample()
		for drone_id in ids:
			heat.offer_sensor_heat(drone_id, Vector3i.ZERO, 0.3 if drone_id == 0 else 0.7, DECAY)
			heat.offer_sensor_heat(drone_id, Vector3i.ONE, 0.6, DECAY)
		heat.finish_sensor_sample(DECAY)
		assert(is_equal_approx(heat.team_heat_gain, 1.3))
		assert(is_equal_approx(heat.get_drone_heat_gain(0), 0.3))
		assert(is_equal_approx(heat.get_drone_heat_gain(1), 1.0))
		heat.begin_sensor_sample()
		heat.offer_sensor_heat(0, Vector3i.ZERO, 0.7, DECAY)
		heat.finish_sensor_sample(DECAY)
		assert(is_equal_approx(heat.team_heat_gain, 1.3))
		heat.advance(2.0, DECAY, 4)
		heat.begin_sensor_sample()
		heat.offer_sensor_heat(0, Vector3i.ZERO, 0.7, DECAY)
		heat.finish_sensor_sample(DECAY)
		assert(is_equal_approx(heat.team_heat_gain, 1.5))
		assert(is_equal_approx(heat.get_drone_heat_gain(0), 0.5))
		heat.reset()
		assert(heat.team_heat_gain == 0.0 and heat.get_drone_heat_gain(0) == 0.0)

func _check_revisits() -> void:
	const DECAY := 300.0
	var heat := Heat.new()
	heat.revisit_seconds = 3.0
	heat.offer_sensor_heat(0, Vector3i.ZERO, 0.8, DECAY)
	heat.advance(2.0, DECAY, 4)
	heat.offer_sensor_heat(0, Vector3i.ZERO, 0.8, DECAY)
	heat.advance(2.0, DECAY, 4)
	heat.offer_sensor_heat(1, Vector3i.ZERO, 0.1, DECAY)
	assert(heat.revisit_events == 0)
	heat.advance(1.0, DECAY, 4)
	heat.begin_sensor_sample()
	heat.offer_sensor_heat(1, Vector3i.ZERO, 0.5, DECAY)
	heat.offer_sensor_heat(0, Vector3i.ZERO, 0.8, DECAY)
	heat.offer_sensor_heat(0, Vector3i.ONE, 0.8, DECAY)
	heat.finish_sensor_sample(DECAY)
	assert(heat.revisit_events == 1 and heat.revisited_percent(4) == 25.0)
	heat.advance(3.0, DECAY, 4)
	heat.offer_sensor_heat(1, Vector3i.ZERO, 0.5, DECAY)
	assert(heat.revisit_events == 2 and heat.revisited_percent(4) == 25.0)
	heat.forget_cell(Vector3i.ZERO, DECAY)
	heat.offer_sensor_heat(1, Vector3i.ZERO, 0.5, DECAY)
	assert(heat.revisit_events == 2 and heat.revisited_percent(4) == 0.0)
	heat.reset()
	assert(heat.revisit_events == 0 and heat.revisited_percent(4) == 0.0)

func _check_occupancy() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var zones = preload("res://scripts/no_fly_zone_manager.gd").new()
	zones.name = "NoFlyZoneManager"
	zones.num_zones = 0
	world.add_child(zones)
	var grid := GridManager.new()
	grid.show_boundary_lines = false
	grid.mission = "patrol"
	world.add_child(grid)
	var first := Node3D.new()
	var second := Node3D.new()
	root.add_child(first)
	root.add_child(second)
	first.position = Vector3(1.5, 1.5, 1.5)
	second.position = first.position
	grid.patrol_heat.add_heat(Vector3i.ONE, 0.7, grid.heat_decay_seconds)
	grid.register_obstacle(first)
	grid.register_obstacle(second)
	assert(grid.patrol_heat.total_heat == 0.0)
	assert(grid.total_traversable_cells == 26999)
	grid.unregister_obstacle(first)
	grid.unregister_obstacle(first)
	assert(not grid.is_cell_strictly_free(Vector3i.ONE))
	assert(grid.total_traversable_cells == 26999)
	grid.register_obstacle(Vector3i.ONE)
	grid.register_obstacle(Vector3i.ONE)
	grid.unregister_obstacle(second)
	assert(not grid.is_cell_strictly_free(Vector3i.ONE))
	grid.unregister_obstacle(Vector3i.ONE)
	assert(grid.is_cell_strictly_free(Vector3i.ONE))
	assert(grid.total_traversable_cells == 27000)

	zones.instantiate_zone(Rect2(4, 4, 2, 2))
	grid.reset_grid()
	assert(grid.nfz_cells.size() == 120)
	assert(not grid.is_cell_strictly_free(Vector3i(4, 29, 4)))
	assert(grid.total_traversable_cells == 26880)
	var origin := grid.grid_to_world(Vector3i.ZERO)
	assert(grid.get_frontier_centroids(1, origin)[0] == origin)
	grid.register_blocked_cell(Vector3i.ZERO)
	assert(grid.get_frontier_centroids(1, origin)[0] != origin)
	grid.unregister_blocked_cell(Vector3i.ZERO)
	assert(grid.get_frontier_centroids(1, origin)[0] == origin)
