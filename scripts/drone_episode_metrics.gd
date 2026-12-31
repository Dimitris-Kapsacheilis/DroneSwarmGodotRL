extends RefCounted

## Stateless helpers. The controller owns all simulation state.

static func _snapshot_terminal_stats(controller) -> void:
	var coverage: float = 0.0

	if is_instance_valid(controller.grid_manager):
		coverage = controller.grid_manager.get_coverage_percentage()

	var reason: String = ""

	if (
		is_instance_valid(controller.swarm_controller)
		and controller._has_property(controller.swarm_controller, "last_failure_reason")
	):
		reason = str(controller.swarm_controller.get("last_failure_reason"))

	var success: bool = is_instance_valid(controller.grid_manager) and not controller.grid_manager.is_patrol() and not controller.grid_manager.is_route_mission() and coverage >= controller.coverage_threshold and (reason.is_empty() or reason == "Coverage Success [SUCCESS]")

	if is_instance_valid(controller.grid_manager) and controller.grid_manager.is_route_mission() and controller.grid_manager.route_mission:
		success = controller.grid_manager.route_mission.succeeded and reason == "Mission Success [SUCCESS]"
	var swarm_obs: bool = controller.hit_obstacle or ("Obstacle" in reason)
	var swarm_team: bool = controller.hit_teammate or ("Teammate" in reason)
	var swarm_battery: bool = controller.battery_depleted or ("Battery" in reason)

	controller._terminal_snapshot = [
		float(coverage),
		1.0 if success else 0.0,
		1.0 if swarm_obs else 0.0,
		1.0 if controller.violated else 0.0,
		1.0 if swarm_team else 0.0,
		1.0 if swarm_battery else 0.0
	]

static func _domain_evaluation_diagnostics(controller) -> Dictionary:
	if controller.drone.domain_model == null or not controller.drone.domain_model.enabled:
		return {}
	var domain = controller.drone.domain_model
	var result: Dictionary = domain.diagnostics()
	if controller.grid_manager.mission == "coverage":
		result["verified_coverage_pct"] = controller.grid_manager.get_coverage_percentage()
		result["estimated_coverage_pct"] = 100.0 * domain.coverage_estimate_without_truth(controller.grid_manager.grid_size) if domain.active or controller.adjacent_safety == "estimated" else result.verified_coverage_pct
		result["reached_95"] = result.verified_coverage_pct >= 95.0
		result["recovery_started"] = controller.swarm_controller.recovery_vehicle >= 0
		result["recovery_verified"] = controller.swarm_controller.last_failure_reason in ["Recovery Completed", "Recovery Landed"]
		result["fleet"] = []
		var used = 0.0
		if is_instance_valid(controller.swarm_controller):
			for vehicle in controller.swarm_controller.drones:
				var nav = vehicle.get_node("Navigator")
				var reserve = maxf(vehicle.battery_reserve_abort, 0.1)
				result.fleet.append({"id": vehicle.drone_id,
					"motion": nav.motion_diagnostics() if nav.has_method("motion_diagnostics") else {},
					"battery": vehicle.battery_diagnostics() if vehicle.has_method("battery_diagnostics") else {},
					"recovered_with_reserve": result.recovery_verified and controller.swarm_controller.recovery_vehicle == vehicle.drone_id and vehicle.get_battery_ratio() >= reserve})
				used += maxf(0.0, vehicle.max_battery * domain.initial_charge(vehicle.drone_id) - vehicle.current_battery)
		result["energy_seconds_per_verified_voxel"] = used / controller.grid_manager.visited_cells.size() if not controller.grid_manager.visited_cells.is_empty() else null
	return result

static func get_terminal_info(controller) -> Dictionary:
	controller._snapshot_terminal_stats()
	var route_metrics: Dictionary = {}
	if controller.grid_manager.is_route_mission() and controller.grid_manager.route_mission:
		route_metrics = controller.grid_manager.route_mission.metrics(controller.swarm_controller.drones.size())
	return {
		"drone_id": controller.drone.drone_id,
		"collision_event": controller.swarm_controller.collision_event.duplicate(true) if is_instance_valid(controller.swarm_controller) else {},
		"drone_distance": controller.navigator.episode_distance if is_instance_valid(controller.navigator) else 0.0,
		"motion_safety_interventions": controller.navigator.safety_interventions if is_instance_valid(controller.navigator) else 0,
		"contact_fraction": route_metrics.get("contact_fraction", 0.0),
		"distance_error": route_metrics.get("distance_error", 0.0),
		"longest_loss": route_metrics.get("longest_loss", 0.0),
		"reacquisition_seconds": route_metrics.get("reacquisition_seconds", 0.0),
		"formation_rms": route_metrics.get("formation_rms", 0.0),
		"formation_worst": route_metrics.get("formation_worst", 0.0),
		"formation_time": route_metrics.get("formation_time", 0.0),
		"minimum_separation": route_metrics.get("minimum_separation") if controller.grid_manager.is_route_mission() else (
			controller.swarm_controller.minimum_swept_separation if is_instance_valid(controller.swarm_controller) and is_finite(controller.swarm_controller.minimum_swept_separation) else null),
		"layout_hash": controller.swarm_controller.layout_hash,
		"start_state_hash": controller.swarm_controller.start_state_hash,
		"termination_reason": controller.swarm_controller.last_failure_reason if is_instance_valid(controller.swarm_controller) else "",
		"coverage_pct": controller._terminal_snapshot[0],
		"is_success": controller._terminal_snapshot[1] > 0.0,
		"hit_obstacle": controller._terminal_snapshot[2] > 0.0,
		"hit_wildlife": controller.hit_wildlife,
		"hit_moving_obstacle": controller.hit_moving_obstacle,
		"moving_obstacle_proximity_samples": controller.moving_obstacle_near_samples,
		"moving_obstacle_min_clearance": controller.moving_obstacle_min_clearance if is_finite(controller.moving_obstacle_min_clearance) else -1.0,
		"wildlife_proximity_samples": controller.wildlife_near_ticks,
		"wildlife_min_clearance": controller.wildlife_min_clearance if is_finite(controller.wildlife_min_clearance) else -1.0,
		"hit_nfz": controller._terminal_snapshot[3] > 0.0,
		"hit_teammate": controller._terminal_snapshot[4] > 0.0,
		"battery_depleted": controller._terminal_snapshot[5] > 0.0,
		"battery_reserve_abort": "Reserve Abort" in controller.swarm_controller.last_failure_reason,
		"recovery_outcome": controller.swarm_controller.last_failure_reason if is_instance_valid(controller.swarm_controller) and "Recovery" in controller.swarm_controller.last_failure_reason else "",
		"recovery_ticks": controller.swarm_controller.recovery_ticks if is_instance_valid(controller.swarm_controller) else 0,
		"recovery_moves": controller.swarm_controller.recovery_moves if is_instance_valid(controller.swarm_controller) else 0,
		"timed_command_drops": controller.timed_command_drops,
		"timed_command_expirations": controller.timed_command_expirations,
		"timed_command_deliveries": controller.timed_command_deliveries,
		"timed_command_ack_counts": controller.timed_command_ack_counts.duplicate(),
		"timed_command_last_ack": controller.timed_command_last_ack.duplicate(),
		"timed_command_timeline": controller.timed_command_timeline.duplicate(),
		"timed_command_received_ack": controller.timed_command_received_ack.duplicate(),
		"timed_ack_lost": controller.timed_ack_lost,
		"timed_ack_delivered": controller.timed_ack_delivered,
		"timed_ack_pending": controller.timed_ack_packets.size(),
		"timed_ack_timeouts": controller.timed_ack_timeouts,
		"battery_min_ratio": controller.drone.get_battery_ratio(),
		"battery_reserve_breached": controller.drone.get_battery_ratio() < 0.10,
		"domain_diagnostics": JSON.stringify(controller._domain_evaluation_diagnostics()) if controller.drone.domain_model != null and controller.drone.domain_model.enabled else "",
		"domain_geometry_record": JSON.stringify(controller.swarm_controller.map_geometry_diagnostics) if is_instance_valid(controller.swarm_controller) else "",
		"domain_episode_record": JSON.stringify(controller.drone.domain_model.episode_record()) if controller.drone.domain_model != null and controller.drone.domain_model.enabled else "",
		"estimated_coverage_pct": 100.0 * controller.drone.domain_model.coverage_estimate_without_truth(controller.grid_manager.grid_size) if controller.drone.domain_model != null and (controller.drone.domain_model.active or controller.adjacent_safety == "estimated") and controller.grid_manager.mission == "coverage" else controller._terminal_snapshot[0],
		"patrol_heat_pct": controller.grid_manager.patrol_heat.heat_percent,
		"patrol_heat_score": controller.grid_manager.patrol_heat.total_heat,
		"patrol_mean_heat_pct": 100.0 * controller.grid_manager.patrol_heat.score_integral / maxf(controller.grid_manager.patrol_heat.elapsed, 0.001),
		"patrol_mean_cold_pct": controller.grid_manager.patrol_heat.mean_cold_percent() if controller.grid_manager.is_patrol() else 0.0,
		"patrol_team_heat_gain": controller.grid_manager.patrol_heat.team_heat_gain,
		"patrol_drone_heat_gain": controller.grid_manager.patrol_heat.get_drone_heat_gain(controller.drone.drone_id),
		"patrol_revisit_events": controller.grid_manager.patrol_heat.revisit_events,
		"patrol_revisited_pct": controller.grid_manager.patrol_heat.revisited_percent(controller.grid_manager.total_traversable_cells),
		"busy_action_pct": 100.0 * controller._busy_policy_actions / maxi(1, controller._policy_decisions),
		"policy_decisions": controller._policy_decisions,
		"busy_actions": controller._busy_policy_actions,
		"joint_denials": controller.joint_denials,
		"joint_denial_streak": controller.joint_denial_streak,
		"joint_max_denial_streak": controller.joint_max_denial_streak,
		"started_moves": controller._started_moves,
		"hold_actions": controller._hold_actions,
		"hold_action_pct": 100.0 * controller._hold_actions / maxi(1, controller._policy_decisions),
		"started_move_pct": 100.0 * controller._started_moves / maxi(1, controller._policy_decisions),
		"rejected_moves": controller._rejected_moves,
		"static_rejections": controller._static_rejections,
		"dynamic_rejections": controller._dynamic_rejections,
		"safety_aborts": controller._safety_aborts,
	}
