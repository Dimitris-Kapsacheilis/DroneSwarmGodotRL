extends SceneTree


func _initialize() -> void:
	_check_sandbox.call_deferred()


func _check_sandbox() -> void:
	var sandbox := preload("res://scenes/sandbox.tscn").instantiate()
	root.add_child(sandbox)
	current_scene = sandbox
	await process_frame
	await process_frame
	var hud: CanvasLayer = sandbox.hud
	assert(sandbox.swarm.drones.size() == 1 and sandbox.movement == 0)
	assert(not sandbox.sync_node.connected and sandbox.sync_node.agents_training.is_empty())
	assert(is_instance_valid(hud.trainer) and is_instance_valid(hud.airsim))

	if "--sandbox-test-trainer" in OS.get_cmdline_args() + OS.get_cmdline_user_args():
		hud.rl_port.value = float(sandbox.sync_node._get_port())
		hud.trainer.button_pressed = true
		for _attempt in range(120):
			await process_frame
			if sandbox.sync_node.connected:
				break
		assert(sandbox.sync_node.connected and sandbox.sync_node.agents_training.size() == 1)
		while sandbox.sync_node.connected:
			await process_frame
		await process_frame
		assert(not paused and not hud.trainer.button_pressed)
		print("Passed sandbox RL toggle, roster handshake and disconnect.")
		quit()
		return

	sandbox.grid.sensor_sampling_enabled = false
	sandbox.grid.clear_sensor_history()
	sandbox.grid.sample_sensor_footprints()
	var drone: Node3D = sandbox.get_selected_drone()
	var origin: Vector3i = sandbox.grid.world_to_grid(drone.global_position)
	assert(sandbox.grid.patrol_heat.cells.has(origin + 5 * Vector3i.FORWARD))
	hud._change_sensor("cone_length_voxels", 3)
	sandbox.grid.sample_sensor_footprints()
	assert(not sandbox.grid.patrol_heat.cells.has(origin + 5 * Vector3i.FORWARD))
	assert(sandbox.grid.patrol_heat.cells.has(origin + 3 * Vector3i.FORWARD))
	assert(sandbox.grid.patrol_heat.total_heat > 0)
	if DisplayServer.get_name() != "headless":
		hud._change_sensor("cone_length_voxels", 5)
		sandbox.grid.sample_sensor_footprints()
		await create_timer(0.35).timeout
		await RenderingServer.frame_post_draw
		assert(root.get_texture().get_image().save_png("res://.godot/sandbox_preview.png") == OK)
		var nav := drone.get_node("Navigator")
		var hull := drone.get_node("MeshInstance3D") as MeshInstance3D
		var original_body := drone.global_basis
		var original_scale := hull.global_basis.get_scale()
		nav.flight_speed = 100.0
		assert(nav.start_direct_segment(origin + Vector3i.LEFT))
		nav._physics_process(1.0 / 60.0)
		assert(nav.sensor_heading.is_equal_approx(Vector3.LEFT))
		assert((-hull.global_basis.z).normalized().is_equal_approx(Vector3.LEFT))
		assert(drone.global_basis.is_equal_approx(original_body))
		assert(hull.global_basis.get_scale().is_equal_approx(original_scale))
		sandbox.grid.clear_sensor_history()
		sandbox.grid.sample_sensor_footprints()
		var moved_cell: Vector3i = sandbox.grid.world_to_grid(drone.global_position)
		assert(sandbox.grid.patrol_heat.cells.has(moved_cell + 5 * Vector3i.LEFT))
		assert(not sandbox.grid.patrol_heat.cells.has(moved_cell + 5 * Vector3i.FORWARD))
		nav.set_sensor_heading(Vector3.UP)
		assert((-hull.global_basis.z).normalized().is_equal_approx(Vector3.UP))
		nav.flight_speed = sandbox.flight_speed
	var before := drone.global_position
	hud._movement_changed(2)
	for _tick in range(12):
		await physics_frame
	assert(not drone.global_position.is_equal_approx(before))
	hud._movement_changed(0)

	sandbox.swarm.num_drones = 3
	sandbox.get_node("NoFlyZoneManager").num_zones = 2
	sandbox.get_node("Obstacles").spawn_count = 2
	sandbox.rebuild_layout()
	hud._refresh_drones()
	assert(sandbox.swarm.drones.size() == 3 and hud.drone_picker.item_count == 3)
	hud._select_drone(1)
	hud.solo_sensor.button_pressed = true
	assert(sandbox.grid.sensor_drone_filter == 1)
	hud.solo_sensor.button_pressed = false
	assert(sandbox.get_node("NoFlyZoneManager").zones.size() == 2)
	assert(get_nodes_in_group("obstacles").size() == 2)
	sandbox.swarm.num_drones = 1
	sandbox.rebuild_layout()
	assert(get_nodes_in_group("drones").size() == 1)
	assert(get_nodes_in_group("AGENT").size() == 1)

	var peer := PacketPeerUDP.new()
	assert(peer.bind(0, "127.0.0.1") == OK)
	var test_port := peer.get_local_port()
	peer.close()
	hud.udp_port.value = test_port
	hud.airsim.button_pressed = true
	assert(paused and sandbox.map_receiver != null and not sandbox.sync_node.connected)
	assert(peer.set_dest_address("127.0.0.1", test_port) == OK)
	assert(peer.put_packet(JSON.stringify({"type":"octomap_chunk", "frame_id":"map", "map_id":1,
		"chunk":0, "chunks":1, "resolution":1.0, "voxels":[[0, 0, 0, 1.0]]}).to_utf8_buffer()) == OK)
	for _attempt in range(120):
		await process_frame
		if sandbox.map_receiver.has_complete_map:
			break
	assert(sandbox.map_receiver.has_complete_map)
	hud.airsim.button_pressed = false
	assert(not paused and sandbox.map_receiver == null and not hud.map_container.visible)
	print("Passed sandbox sensor adjustments, rendered flight heading, scene edits and AirSim map toggle.")
	quit()
