extends RefCounted

## Stateless helpers. The controller owns all simulation state.

static func get_reward(controller) -> float:
	var cost = controller._plan_cost
	controller._plan_cost = 0.0
	if is_instance_valid(controller.grid_manager) and controller.grid_manager.mission == "coverage":
		controller._coverage_elapsed_steps += 1
		cost += controller.coverage_time_coefficient * controller._coverage_elapsed_steps
	if controller.obstacle_risk_weight > 0.0 and is_instance_valid(controller.drone):
		cost += controller.obstacle_risk_weight * controller._obstacle_risk_cost()
	return controller._mission_reward() - cost

static func _obstacle_risk_cost(controller) -> float:
	var pos: Vector3 = controller.drone.global_position
	var vel = controller._get_drone_velocity()
	var risk = 0.0
	for body in controller.get_tree().get_nodes_in_group("obstacles"):
		if pos.distance_squared_to(body.global_position) >= 64.0:
			continue
		var distance: float = pos.distance_to(body.global_position)
		if body.has_method("distance_to_surface"):
			distance = body.distance_to_surface(pos)
		else:
			var tag = body.get_node_or_null("ObstacleTag")
			if tag != null and controller._has_property(tag, "bounding_radius"):
				distance = maxf(0.0, distance - float(tag.bounding_radius))
		var closeness = clampf(1.0 - distance / maxf(controller.obstacle_danger_radius, 0.001), 0.0, 1.0)
		var direction: Vector3 = body.global_position - pos
		var closing = maxf(0.0, -direction.normalized().dot(controller._extract_velocity(body) - vel))
		var speed_factor = clampf(closing / maxf(controller.max_velocity_reference, 0.001), 0.0, 1.0)
		risk = maxf(risk, closeness * closeness * (1.0 + speed_factor))
	return risk

static func coverage_speed_reward(max_bonus: float, elapsed: int, limit: int) -> float:
	var remaining = clampf(1.0 - float(elapsed) / maxi(1, limit), 0.0, 1.0)
	return max_bonus * remaining * remaining

static func _mission_reward(controller) -> float:
	if not is_instance_valid(controller.grid_manager):
		return 0.0

	if controller.grid_manager.is_patrol():
		return controller._get_patrol_reward()
	if controller.grid_manager.is_route_mission():
		var route_reward = 0.0
		var mission = controller.grid_manager.route_mission
		if mission:
			route_reward = mission.take_credit(controller.drone.drone_id)
		if controller._invalid_move_penalized:
			controller._invalid_move_penalized = false
			route_reward -= controller.patrol_invalid_move_penalty
		return route_reward - controller._get_failure_penalty()

	# Consume team discoveries on the tick of the scan. Macro PPO discounts
	# these ticks itself, including time spent in flight or on a rejected move.
	var current_voxels = controller.grid_manager.visited_cells.size()
	var discoveries = maxi(0, current_voxels - controller.previous_discovered_voxels)
	controller.previous_discovered_voxels = current_voxels
	var credited: float = float(discoveries)
	if controller.grid_manager.individual_discovery_fraction > 0.0:
		var fraction: float = controller.grid_manager.individual_discovery_fraction
		var individual: float = controller.grid_manager.take_discovery_credit(controller.drone.drone_id)
		var count: int = controller.get_tree().get_nodes_in_group("drones").size()
		credited = (1.0 - fraction) * discoveries + fraction * individual * count
	var scan_reward = credited * controller.voxel_reward_weight
	if controller.coverage_reward_total >= 0.0:
		scan_reward = controller.coverage_reward_total * credited / maxi(1, controller.grid_manager.total_traversable_cells)
	var rejected = controller._invalid_move_penalized
	controller._invalid_move_penalized = false
	if rejected:
		scan_reward -= controller.invalid_move_penalty
	var failure_penalty = controller._get_failure_penalty()
	if failure_penalty > 0.0:
		return scan_reward - failure_penalty

	# All drones receive the completion bonus, including those still in transit.
	var coverage: float = controller.grid_manager.get_coverage_percentage()
	if coverage >= controller.coverage_threshold and (
		not is_instance_valid(controller.swarm_controller)
		or not controller.swarm_controller.swarm_failed
		or controller.swarm_controller.last_failure_reason == "Coverage Success [SUCCESS]"
	):
		if is_instance_valid(controller.swarm_controller):
			controller.swarm_controller.trigger_swarm_failure("Coverage Success [SUCCESS]", controller.actions_taken)
		controller.done = true
		controller.needs_reset = true
		var limit = maxi(1, controller.max_episode_steps)
		var scene = controller.get_tree().current_scene
		if scene and scene.has_node("Sync"):
			var sync = scene.get_node("Sync")
			if sync.max_episode_timesteps > 0:
				limit = sync.max_episode_timesteps
		return scan_reward + controller.completion_bonus + controller.coverage_speed_reward(controller.coverage_speed_bonus, controller._coverage_elapsed_steps, limit)

	# Apply movement shaping once, when this action finishes.
	if rejected or controller._navigator_has_target() or controller.executing_mpc_batch or not is_instance_valid(controller.drone):
		return scan_reward

	var pos: Vector3 = controller.drone.global_position
	var vel: Vector3 = controller._get_drone_velocity()
	var current_cell: Vector3i = controller._get_current_grid_pos()

	# 1. Revisit penalty.
	var revisit_total: float = 0.0

	if controller.recent_positions.has(current_cell):
		revisit_total = (
			controller.revisit_penalty
			* float(controller.recent_positions.count(current_cell))
		)

	controller.recent_positions.append(current_cell)

	if controller.recent_positions.size() > controller.MAX_RECENT_POSITIONS:
		controller.recent_positions.pop_front()

	controller.reward = scan_reward - revisit_total

	if controller._waypoint_aborted_due_to_hazard:
		controller._waypoint_aborted_due_to_hazard = false
		controller.reward -= controller.dangerous_action_penalty

	# 3. Frontier shaping.
	if controller._frontier_target.is_finite():
		var progress: float = clampf(
			controller._decision_origin.distance_to(controller._frontier_target) - pos.distance_to(controller._frontier_target),
			-1.0,
			1.0
		)

		controller.reward += progress * controller.frontier_shaping_weight

	# 4. Dynamic obstacle proximity.
	var proximity_penalty: float = 0.0

	for distance in controller._current_obstacle_distances:
		if distance < controller.obstacle_danger_radius:
			var closeness: float = clampf(
				1.0 - distance / maxf(controller.obstacle_danger_radius, 0.001),
				0.0,
				1.0
			)

			proximity_penalty += closeness * closeness

	controller.reward -= proximity_penalty * controller.obstacle_proximity_weight

	# Closing-speed penalty.
	if (
		controller._current_nearest_obstacle_dist < controller.obstacle_danger_radius
		and controller._current_nearest_closing_speed > 0.0
	):
		var danger: float = 1.0 - (
			controller._current_nearest_obstacle_dist
			/ maxf(controller.obstacle_danger_radius, 0.001)
		)

		var closing: float = clampf(
			controller._current_nearest_closing_speed
			/ maxf(controller.max_velocity_reference, 0.001),
			0.0,
			1.5
		)

		controller.reward -= (
			danger
			* closing
			* controller.obstacle_closing_penalty_weight
		)

	# Obstacle-distance shaping.
	if controller._prev_nearest_obstacle_dist >= 0.0:
		var obstacle_progress: float = clampf(
			controller._current_nearest_obstacle_dist
			- controller._prev_nearest_obstacle_dist,
			-1.0,
			1.0
		)

		controller.reward += obstacle_progress * controller.obstacle_shaping_weight

	controller._prev_nearest_obstacle_dist = controller._current_nearest_obstacle_dist

	# 5. Transit near misses.
	if controller._transit_min_obstacle_dist < controller.critical_obstacle_radius:
		var severity: float = clampf(
			1.0 - (
				controller._transit_min_obstacle_dist
				/ maxf(controller.critical_obstacle_radius, 0.001)
			),
			0.0,
			1.0
		)

		controller.reward -= (
			severity * severity * controller.transit_near_miss_weight
		)

	controller._transit_min_obstacle_dist = INF

	# 6. Teammate proximity, closing speed and dispersion.
	var team_proximity_penalty: float = 0.0

	for teammate in controller._get_teammates():
		var distance: float = pos.distance_to(teammate.global_position)

		if distance < controller.teammate_danger_radius:
			var closeness: float = clampf(
				1.0 - distance / maxf(controller.teammate_danger_radius, 0.001),
				0.0,
				1.0
			)

			team_proximity_penalty += closeness * closeness

			var relative_velocity: Vector3 = (
				controller._get_node_velocity(teammate) - vel
			)

			var to_team: Vector3 = teammate.global_position - pos

			var closing_speed: float = -(
				to_team.dot(relative_velocity)
				/ maxf(distance, 0.001)
			)

			if closing_speed > 0.0:
				var closing_factor: float = clampf(
					closing_speed
					/ maxf(controller.max_velocity_reference, 0.001),
					0.0,
					1.5
				)

				controller.reward -= (
					closeness
					* closing_factor
					* controller.teammate_closing_penalty_weight
				)

		elif distance < controller.teammate_danger_radius * 2.0:
			controller.reward += controller.swarm_dispersion_bonus_weight * 0.1

	controller.reward -= team_proximity_penalty * controller.teammate_proximity_weight

	return controller.reward

static func _get_patrol_reward(controller) -> float:
	var heat = controller.grid_manager.patrol_heat
	var drone_heat_gain: float = heat.get_drone_heat_gain(controller.drone.drone_id)
	var heat_reward = controller.patrol_heat_reward_weight * (float(heat.score_integral) - controller._previous_heat_integral)
	var new_heat_reward = controller.patrol_team_gain_reward_weight * (float(heat.team_heat_gain) - controller._previous_team_heat_gain)
	new_heat_reward += controller.patrol_drone_gain_reward_weight * (drone_heat_gain - controller._previous_drone_heat_gain)
	new_heat_reward += controller.patrol_revisit_reward_weight * (int(heat.revisit_events) - controller._previous_revisit_events)
	heat_reward += new_heat_reward / maxi(1, controller.grid_manager.total_traversable_cells)
	controller._previous_heat_integral = heat.score_integral
	controller._previous_team_heat_gain = heat.team_heat_gain
	controller._previous_drone_heat_gain = drone_heat_gain
	controller._previous_revisit_events = heat.revisit_events
	if controller._invalid_move_penalized:
		controller._invalid_move_penalized = false
		heat_reward -= controller.patrol_invalid_move_penalty
	if controller._waypoint_aborted_due_to_hazard:
		controller._waypoint_aborted_due_to_hazard = false
		heat_reward -= controller.dangerous_action_penalty

	return heat_reward - controller._get_failure_penalty()

static func _get_failure_penalty(controller) -> float:
	# Episodes end for the swarm, while each drone pays for its own failure.
	if controller.violated:
		return controller.nfz_violation_penalty
	if controller.hit_obstacle:
		return controller.obstacle_collision_penalty
	if controller.hit_teammate:
		return controller.teammate_collision_penalty
	if controller.battery_depleted:
		return controller.battery_depletion_penalty
	return 0.0
