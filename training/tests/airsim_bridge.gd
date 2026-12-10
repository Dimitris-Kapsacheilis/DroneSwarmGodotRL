extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var live := "--live" in OS.get_cmdline_user_args()
	var live_depth := "--live-depth-map" in OS.get_cmdline_user_args()
	if "--main-fixture" in OS.get_cmdline_user_args():
		await _check_main()
		return
	var required_streams := 1 if "--live-map" in OS.get_cmdline_user_args() else (0 if live else 2)
	var viewer = preload("res://scenes/airsim/octomap_viewer.tscn").instantiate()
	viewer.drone_count = 8
	root.add_child(viewer)
	current_scene = viewer
	var bridge = viewer.bridge
	var ok := await _wait_until(func(): return bridge.connected_drones == 8 and bridge.maps.size() >= required_streams)
	if not ok:
		_fail("Expected eight named mirrors and %d map streams; got %s" % [required_streams, bridge.status])
		return
	for layer in bridge.maps.values():
		if not live_depth and (layer.occupied_count != 1 or layer.free_count != 1):
			_fail("Expected independently counted free and occupied leaves")
			return
		if not live and DisplayServer.get_name() != "headless":
			var occupied_x: float = layer.get_node("Occupied").multimesh.get_instance_transform(0).origin.x
			var free_x: float = layer.get_node("Free").multimesh.get_instance_transform(0).origin.x
			if occupied_x != 10.0 or free_x != 14.0:
				_fail("Expected the rendered maps to preserve NED coordinates")
				return
	var stationary_revision: int = bridge.maps[0].revision if live_depth and bridge.maps.has(0) else 0
	var stationary_leaves: int = bridge.maps[0].occupied_count + bridge.maps[0].free_count if stationary_revision else 0
	viewer._set_demo(true)
	ok = await _wait_until(func(): return bridge.acknowledged_waypoints == 8)
	if not ok or viewer.drones[0].position == viewer.spawns[0]:
		_fail("Expected acknowledged per-drone waypoints and moving Godot markers")
		return
	if live_depth and not await _wait_until(func(): return (bridge.maps.has(0) and
			bridge.maps[0].revision >= stationary_revision + 16 and
			bridge.maps[0].occupied_count > 1 and bridge.maps[0].free_count > 1 and
			bridge.maps[0].occupied_count + bridge.maps[0].free_count > stationary_leaves), 100000):
		_fail("Expected new depth snapshots after the drones started moving")
		return
	if "--capture-map" in OS.get_cmdline_user_args() and DisplayServer.get_name() != "headless":
		await RenderingServer.frame_post_draw
		root.get_texture().get_image().save_png("res://.godot/airsim_live_depth.png")
	bridge.show_free_voxels(false)
	if DisplayServer.get_name() != "headless" and bridge.maps.has(0) and bridge.maps[0].get_node("Free").visible:
		_fail("Expected the free voxel layer to be independently hideable")
		return
	if live_depth:
		print("Passed real AirSim depth OctoMap: revision %d, %d occupied, %d free, 8 mirrored drones." % [
			bridge.maps[0].revision, bridge.maps[0].occupied_count, bridge.maps[0].free_count,
		])
	else:
		print("Passed live AirSim test scene: 8 mirrors and waypoint IDs, %d ROS map(s)." % bridge.maps.size() if live else
			"Passed AirSim test scene: 8 mirrors, waypoint IDs, 2 maps, free and occupied voxels.")
	quit()

func _check_main() -> void:
	var scene = preload("res://scenes/swarm_test.tscn").instantiate()
	root.add_child(scene)
	current_scene = scene
	if scene.airsim_bridge != null:
		_fail("The main bridge must be off by default")
		return
	scene.set_airsim_bridge(true)
	var ok := await _wait_until(func(): return scene.airsim_bridge.connected_drones == 3)
	if not ok:
		_fail("Main swarm did not register its existing drones: %s" % scene.airsim_bridge.status)
		return
	if "--live-depth-map" in OS.get_cmdline_user_args():
		ok = await _wait_until(func(): return scene.airsim_bridge.maps.has(0))
		if not ok:
			_fail("Main swarm did not receive the live map")
			return
		var revision: int = scene.airsim_bridge.maps[0].revision
		ok = await _wait_until(func(): return scene.airsim_bridge.maps[0].revision > revision)
		if not ok:
			_fail("Main swarm map did not receive a new depth snapshot")
			return
	var swarm := scene.get_node("Swarm Controller")
	swarm.set_drone_count(5)
	swarm.reset_environment()
	ok = await _wait_until(func(): return scene.airsim_bridge.connected_drones == 5)
	if not ok:
		_fail("Expected the bridge to follow main swarm roster changes")
		return
	scene.set_airsim_bridge(false)
	if scene.airsim_bridge != null:
		_fail("Expected the main bridge to disconnect")
		return
	print("Passed main swarm: bridge defaults off, named roster resized 3 to 5, and disconnected.")
	quit()

func _wait_until(predicate: Callable, timeout_ms: int = 12000) -> bool:
	var deadline := Time.get_ticks_msec() + timeout_ms
	while Time.get_ticks_msec() < deadline:
		if predicate.call():
			return true
		await create_timer(0.1).timeout
	return false

func _fail(reason: String) -> void:
	push_error(reason)
	quit(1)
