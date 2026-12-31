extends RefCounted

## Stateless helpers. The controller owns all simulation state.

static func get_obs(controller) -> Dictionary:
	var expected_size: int = controller.get_expected_observation_size()

	if (
		not is_instance_valid(controller.drone)
		or not is_instance_valid(controller.grid_manager)
	):
		var empty_obs: Array[float] = []
		empty_obs.resize(expected_size)
		empty_obs.fill(0.0)

		return {
			"obs": empty_obs,
			"_metrics": controller._terminal_snapshot
		}

	var domain = controller.drone.domain_model
	var pos: Vector3 = domain.estimated_position(controller.drone.drone_id, controller.drone.global_position) if domain != null else controller.drone.global_position
	# Reuse hazard snapshots across the directional queries in this observation.
	controller._clearance_states.clear()
	controller._clearance_cache_enabled = true
	var vel: Vector3 = controller._get_drone_velocity()
	if domain != null:
		vel = domain.estimated_velocity(controller.drone.drone_id, vel)

	var grid_limits = Vector3(controller.grid_manager.grid_size) * controller.grid_manager.cell_size

	var norm_pos = Vector3(
		pos.x / maxf(grid_limits.x, 0.001),
		pos.y / maxf(grid_limits.y, 0.001),
		pos.z / maxf(grid_limits.z, 0.001)
	)

	var norm_vel: Vector3 = vel / maxf(controller.max_velocity_reference, 0.001)

	var coverage: float = (
		controller.grid_manager.get_coverage_percentage() / 100.0
	)
	if controller.grid_manager.is_patrol():
		coverage = controller.grid_manager.patrol_heat.heat_percent / 100.0
	elif domain != null and (domain.active or controller.adjacent_safety == "estimated") and controller.grid_manager.mission == "coverage":
		coverage = domain.local_coverage(controller.drone.drone_id, controller.grid_manager.grid_size) if domain.onboard_arbitration else domain.coverage_estimate_without_truth(controller.grid_manager.grid_size)

	var battery_ratio: float = controller._get_battery_ratio()
	if domain != null:
		battery_ratio = domain.battery_estimate(controller.drone.drone_id, battery_ratio)

	var obs: Array[float] = [
		controller._noisy(norm_pos.x, controller.position_noise_std, 0.0, 1.0),
		controller._noisy(norm_pos.y, controller.position_noise_std, 0.0, 1.0),
		controller._noisy(norm_pos.z, controller.position_noise_std, 0.0, 1.0),

		controller._noisy(norm_vel.x, controller.velocity_noise_std, -1.0, 1.0),
		controller._noisy(norm_vel.y, controller.velocity_noise_std, -1.0, 1.0),
		controller._noisy(norm_vel.z, controller.velocity_noise_std, -1.0, 1.0),

		coverage,
		controller._noisy(battery_ratio, controller.battery_noise_std, 0.0, 1.0)
	]
	var wind_mps = Vector3.ZERO
	if domain != null and domain.has_source("wind"):
		wind_mps = domain.wind_at(pos, domain.tick)
		if domain.physical_wind_mps < 0.0:
			wind_mps *= controller.navigator.wind_velocity_scale / maxf(controller.navigator.world_units_per_meter, 0.001)
	obs.append(clampf(wind_mps.length() / 30.0, 0.0, 1.0))
	obs.append(wind_mps.normalized().x)
	obs.append(wind_mps.normalized().z)

	# --------------------------------------------------------
	# 1. FRONTIERS
	# --------------------------------------------------------

	var centroids: Array[Vector3] = controller.grid_manager.get_frontier_centroids(
		controller.max_tracked_frontiers, pos, controller.drone.drone_id
	)

	if controller.grid_manager.coordinated_frontiers and not (domain != null and domain.onboard_arbitration) and not controller.grid_manager.is_patrol() and not controller.grid_manager.is_route_mission():
		var assigned: Vector3 = controller.grid_manager.assigned_frontier(controller.drone.drone_id)
		if assigned.is_finite():
			centroids.erase(assigned)
			centroids.push_front(assigned)
			if centroids.size() > controller.max_tracked_frontiers:
				centroids.pop_back()
	controller.cached_centroids = centroids

	for i in range(controller.max_tracked_frontiers):
		if i < centroids.size():
			var rel: Vector3 = (
				centroids[i] - pos
			) / maxf(controller.max_distance_reference, 0.001)

			obs.append_array([
				controller._noisy(rel.x, controller.range_noise_std, -1.0, 1.0),
				controller._noisy(rel.y, controller.range_noise_std, -1.0, 1.0),
				controller._noisy(rel.z, controller.range_noise_std, -1.0, 1.0)
			])
		else:
			obs.append_array([1.0, 1.0, 1.0])

	# --------------------------------------------------------
	# 2. NFZs
	# --------------------------------------------------------

	var nfz_mappings: Array = []

	for zone in controller._get_nfz_nodes():
		var relative: Vector3 = controller._get_relative_vector_to_nfz_aabb(
			pos,
			zone
		)

		nfz_mappings.append({
			"distance": relative.length(),
			"relative": relative
		})

	nfz_mappings.sort_custom(
		func(a: Dictionary, b: Dictionary) -> bool:
			return float(a["distance"]) < float(b["distance"])
	)

	for i in range(controller.max_tracked_nfz):
		if i < nfz_mappings.size():
			var rel: Vector3 = (
				nfz_mappings[i]["relative"]
				/ maxf(controller.max_distance_reference, 0.001)
			)

			obs.append_array([
				controller._noisy(rel.x, controller.range_noise_std, -1.0, 1.0),
				controller._noisy(rel.y, controller.range_noise_std, -1.0, 1.0),
				controller._noisy(rel.z, controller.range_noise_std, -1.0, 1.0)
			])
		else:
			obs.append_array([1.0, 1.0, 1.0])

	# --------------------------------------------------------
	# 3. DYNAMIC OBSTACLES
	# --------------------------------------------------------

	var obstacles: Array = controller._estimated_obstacles() if controller.adjacent_safety == "estimated" else controller._get_obstacles()
	if controller.adjacent_safety == "estimated":
		obstacles.sort_custom(func(a, b): return pos.distance_squared_to(a.pos) < pos.distance_squared_to(b.pos))
	else:
		obstacles.sort_custom(func(a, b): return pos.distance_squared_to(a.global_position) < pos.distance_squared_to(b.global_position))

	var nearest_obstacle_dist: float = INF
	var nearest_closing_speed: float = 0.0

	var tracked_obstacle_distances: Array[float] = []

	# Give nearby moving obstacles priority regardless of appearance.
	if not obstacles.is_empty():
		var nearest = obstacles[0]
		var nearest_pos: Vector3 = nearest.pos if controller.adjacent_safety == "estimated" else nearest.global_position
		var nearest_vel: Vector3 = nearest.vel if controller.adjacent_safety == "estimated" else controller._extract_velocity(nearest)
		nearest_obstacle_dist = pos.distance_to(nearest_pos)
		nearest_closing_speed = -(nearest_pos - pos).normalized().dot(nearest_vel - vel)
	var observed_obstacles = obstacles.duplicate()
	if controller.adjacent_safety != "estimated":
		var moving_nearby = {}
		for body in observed_obstacles:
			moving_nearby[body.get_instance_id()] = pos.distance_squared_to(body.global_position) < 64.0 and controller._extract_velocity(body).length_squared() > 0.0001
		observed_obstacles.sort_custom(func(a, b):
			var pa: bool = moving_nearby[a.get_instance_id()]
			var pb: bool = moving_nearby[b.get_instance_id()]
			if pa != pb:
				return pa
			return pos.distance_squared_to(a.global_position) < pos.distance_squared_to(b.global_position))
	for i in range(controller.max_tracked_obstacles):
		if i < observed_obstacles.size():
			var obstacle = observed_obstacles[i]
			var obstacle_pos: Vector3 = obstacle.pos if controller.adjacent_safety == "estimated" else obstacle.global_position
			var delta_pos: Vector3 = obstacle_pos - pos
			var distance: float = delta_pos.length()

			var obstacle_velocity: Vector3 = obstacle.vel if controller.adjacent_safety == "estimated" else controller._extract_velocity(obstacle)
			var relative_velocity: Vector3 = obstacle_velocity - vel

			var closing_speed: float = 0.0

			if distance > 0.001:
				closing_speed = -(
					delta_pos.dot(relative_velocity) / distance
				)

			var cpa_distance: float = controller._calculate_cpa_distance(
				delta_pos,
				relative_velocity,
				controller.prediction_horizon_seconds
			)

			tracked_obstacle_distances.append(distance)

			var relative_pos: Vector3 = (
				delta_pos / maxf(controller.max_distance_reference, 0.001)
			)

			var relative_vel: Vector3 = (
				relative_velocity / maxf(controller.obstacle_velocity_reference, 0.001)
			)

			obs.append_array([
				controller._noisy(relative_pos.x, controller.range_noise_std, -1.0, 1.0),
				controller._noisy(relative_pos.y, controller.range_noise_std, -1.0, 1.0),
				controller._noisy(relative_pos.z, controller.range_noise_std, -1.0, 1.0),

				controller._noisy(relative_vel.x, controller.velocity_noise_std, -1.0, 1.0),
				controller._noisy(relative_vel.y, controller.velocity_noise_std, -1.0, 1.0),
				controller._noisy(relative_vel.z, controller.velocity_noise_std, -1.0, 1.0),

				controller._noisy(
					closing_speed / maxf(controller.obstacle_velocity_reference, 0.001),
					controller.velocity_noise_std,
					-1.0,
					1.0
				),

				controller._noisy(
					cpa_distance / maxf(controller.max_distance_reference, 0.001),
					controller.range_noise_std,
					0.0,
					1.0
				)
			])

		else:
			tracked_obstacle_distances.append(INF)

			obs.append_array([
				1.0, 1.0, 1.0,
				0.0, 0.0, 0.0,
				0.0, 1.0
			])

	controller._current_obstacle_distances = tracked_obstacle_distances

	# --------------------------------------------------------
	# 4. TEAMMATES: CURRENT STATE
	# --------------------------------------------------------

	var teammates: Array = controller._get_teammates()
	var peer_states = {}
	if domain != null and domain.onboard_arbitration:
		var available: Array = []
		for peer in teammates:
			var packet: Dictionary = domain.onboard_peer(controller.drone.drone_id, peer.drone_id)
			if not packet.is_empty():
				available.append(peer)
				peer_states[peer.drone_id] = packet.state
		teammates = available
	for peer in teammates:
		if peer_states.has(peer.drone_id):
			continue
		var state = {"pos": peer.global_position, "vel": controller._get_node_velocity(peer)}
		if domain != null:
			state = domain.peer_state(controller.drone.drone_id, peer.drone_id, state.pos, state.vel)
		peer_states[peer.drone_id] = state
	teammates.sort_custom(
		func(a: Node3D, b: Node3D) -> bool:
			var da: float = pos.distance_squared_to(peer_states[a.drone_id].pos)
			var db: float = pos.distance_squared_to(peer_states[b.drone_id].pos)
			if da == db and controller.graph_observations:
				return a.drone_id < b.drone_id
			return da < db
	)

	for i in range(controller.max_tracked_teammates):
		if i < teammates.size():
			var teammate: Node3D = teammates[i]

			var peer_position: Vector3 = peer_states[teammate.drone_id].pos
			var peer_velocity: Vector3 = peer_states[teammate.drone_id].vel
			var delta_pos: Vector3 = peer_position - pos
			var distance: float = delta_pos.length()

			var teammate_velocity: Vector3 = peer_velocity
			var relative_velocity: Vector3 = teammate_velocity - vel

			var closing_speed: float = 0.0

			if distance > 0.001:
				closing_speed = -(
					delta_pos.dot(relative_velocity) / distance
				)

			var cpa_distance: float = controller._calculate_cpa_distance(
				delta_pos,
				relative_velocity,
				controller.prediction_horizon_seconds
			)

			var relative_pos: Vector3 = (
				delta_pos / maxf(controller.max_distance_reference, 0.001)
			)

			var norm_relative_vel: Vector3 = (
				relative_velocity / maxf(controller.max_velocity_reference, 0.001)
			)

			obs.append_array([
				controller._noisy(relative_pos.x, controller.range_noise_std, -1.0, 1.0),
				controller._noisy(relative_pos.y, controller.range_noise_std, -1.0, 1.0),
				controller._noisy(relative_pos.z, controller.range_noise_std, -1.0, 1.0),

				controller._noisy(norm_relative_vel.x, controller.velocity_noise_std, -1.0, 1.0),
				controller._noisy(norm_relative_vel.y, controller.velocity_noise_std, -1.0, 1.0),
				controller._noisy(norm_relative_vel.z, controller.velocity_noise_std, -1.0, 1.0),

				controller._noisy(
					closing_speed / maxf(controller.max_velocity_reference * 2.0, 0.001),
					controller.velocity_noise_std,
					-1.0,
					1.0
				),

				controller._noisy(
					cpa_distance / maxf(controller.max_distance_reference, 0.001),
					controller.range_noise_std,
					0.0,
					1.0
				)
			])

		else:
			obs.append_array([
				1.0, 1.0, 1.0,
				0.0, 0.0, 0.0,
				0.0, 1.0
			])

	# --------------------------------------------------------
	# 5. STATIC GRID CLEARANCE
	# --------------------------------------------------------

	var current_grid: Vector3i = controller.grid_manager.world_to_grid(pos) if controller.adjacent_safety == "estimated" else controller._get_current_grid_pos()

	for dir_idx in range(controller.DIRECTIONS.size()):
		var target = controller._direction_sample(current_grid, dir_idx)

		var is_hazard = false

		if not controller.grid_manager.is_within_bounds(target):
			is_hazard = true
		elif not controller._policy_cell_free(target):
			is_hazard = true
		elif not controller._policy_adjacent_safe(current_grid, target):
			is_hazard = true

		obs.append(-1.0 if is_hazard else 1.0)

	# --------------------------------------------------------
	# 6. DYNAMIC CLEARANCE PER DIRECTION
	# --------------------------------------------------------

	for dir_idx in range(controller.DIRECTIONS.size()):
		var target = controller._direction_sample(current_grid, dir_idx)

		if target == current_grid:
			obs.append(1.0)
			continue
		if not controller.grid_manager.is_within_bounds(target):
			obs.append(-1.0)
			continue

		var target_world: Vector3 = controller.grid_manager.grid_to_world(target)
		if controller.adjacent_safety == "estimated":
			obs.append(controller._estimated_directional_clearance(pos, target_world, obstacles, peer_states))
		else:
			var clearance = controller._evaluate_dynamic_clearance(pos, target_world, 0, obstacles, teammates)
			obs.append(clearance.y)

	# --------------------------------------------------------
	# 7. LOCAL MISSION STATE
	# --------------------------------------------------------

	for dir_idx in range(controller.DIRECTIONS.size()):
		var target = controller._direction_sample(current_grid, dir_idx)

		if not controller._policy_cell_free(target):
			obs.append(-1.0)
		elif controller.grid_manager.is_patrol():
			obs.append(1.0 - 2.0 * controller.grid_manager.get_live_patrol_heat(target))
		elif controller.grid_manager.is_route_mission():
			obs.append(0.0)
		else:
			var visited: bool = domain.local_free.get(controller.drone.drone_id, {}).has(target) if domain != null and domain.onboard_arbitration else (domain.known.has(target) if controller.adjacent_safety == "estimated" and domain != null else controller.grid_manager.visited_cells.has(target))
			obs.append(-1.0 if visited else 1.0)

	# --------------------------------------------------------
	# 8. PREDICTED TEAMMATE TRAJECTORIES
	# --------------------------------------------------------

	if controller.action_mode == "trajectory":
		for i in range(controller.max_tracked_teammates):
			var peer = teammates[i].get_node_or_null("AIController3D") if i < teammates.size() else null
			var state: Dictionary = peer_states[teammates[i].drone_id] if i < teammates.size() else {}
			var delayed: bool = domain != null and domain.has_source("communications")
			var plan: Array = state.get("plan", []) if delayed else (peer.published_plan if peer != null else [])
			var cursor: int = state.get("plan_cursor", 0) if delayed else (peer.plan_cursor if peer != null else 0)
			var committed: int = state.get("committed_count", 0) if delayed else (peer.committed_count if peer != null else 0)
			for step in range(controller.mpc_prediction_horizon):
				if step < plan.size():
					var relative: Vector3 = (controller.grid_manager.grid_to_world(plan[step]) - pos) / maxf(controller.max_distance_reference, 0.001)
					relative = relative.clamp(-Vector3.ONE, Vector3.ONE)
					var status = 1.0 if step < cursor + committed else -1.0
					if step < cursor:
						status = 0.5
					obs.append_array([relative.x, relative.y, relative.z, status])
				else:
					obs.append_array([0.0, 0.0, 0.0, 0.0])
	else:
		for i in range(controller.max_tracked_teammates):
			if i < teammates.size():
				var teammate: Node3D = teammates[i]

				var team_pos: Vector3 = peer_states[teammate.drone_id].pos
				var team_vel: Vector3 = peer_states[teammate.drone_id].vel

				for step in range(controller.mpc_prediction_horizon):
					var t: float = (
						float(step + 1)
						/ float(maxi(controller.mpc_prediction_horizon, 1))
					) * controller.mpc_prediction_seconds

					var predicted_pos: Vector3 = team_pos + team_vel * t

					var relative: Vector3 = (
						predicted_pos - pos
					) / maxf(controller.max_distance_reference, 0.001)

					obs.append(
						controller._noisy(relative.x, controller.range_noise_std, -1.0, 1.0)
					)
					obs.append(
						controller._noisy(relative.y, controller.range_noise_std, -1.0, 1.0)
					)
					obs.append(
						controller._noisy(relative.z, controller.range_noise_std, -1.0, 1.0)
					)

			else:
				for step in range(controller.mpc_prediction_horizon):
					obs.append_array([1.0, 1.0, 1.0])

	# --------------------------------------------------------
	# UPDATE REWARD-SHAPING STATE
	# --------------------------------------------------------

	controller._current_nearest_obstacle_dist = (
		nearest_obstacle_dist
		if nearest_obstacle_dist != INF
		else controller.max_distance_reference
	)

	controller._current_nearest_closing_speed = nearest_closing_speed

	var busy = controller._navigator_has_target() or controller.executing_mpc_batch or not controller.pending_timed_command.is_empty() or controller._awaiting_ack_id >= 0
	var target_offset = Vector3.ZERO
	var heading = -controller.drone.global_basis.z.normalized()
	if is_instance_valid(controller.navigator):
		heading = controller.navigator.sensor_heading
		if controller._navigator_has_target():
			target_offset = (controller.navigator.current_target_pos - pos) / (controller.LOCAL_STEP_CELLS * controller.grid_manager.cell_size)
			target_offset = target_offset.clamp(-Vector3.ONE, Vector3.ONE)
	obs.append_array([1.0 if busy else 0.0, target_offset.x, target_offset.y, target_offset.z, heading.x, heading.y, heading.z])
	if controller.grid_manager.is_route_mission():
		var mission = controller.grid_manager.route_mission
		var values: Array = mission.observations[controller.drone.drone_id] if mission else [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
		for i in range(12):
			var scale = controller.max_distance_reference if i < 3 or i >= 9 else (controller.max_velocity_reference if i < 6 else (12.0 if i == 7 else 1.0))
			obs.append(clampf(float(values[i]) / maxf(scale, 0.001), -1.0, 1.0))
	if controller.action_mode == "trajectory":
		# The next free choice starts at the end of the retained commitment.
		var tip = controller.published_plan[controller.plan_cursor + controller.committed_count - 1] if controller.committed_count else current_grid
		for i in range(6):
			var neighbor = tip + controller.DIRECTIONS[i]
			var free = controller._policy_cell_free(neighbor)
			var interest = 0.0
			if free:
				if controller.grid_manager.is_patrol():
					interest = 1.0 - controller.grid_manager.get_live_patrol_heat(neighbor)
				elif controller.adjacent_safety == "estimated" and controller.drone.domain_model != null:
					interest = 0.0 if (controller.drone.domain_model.local_free.get(controller.drone.drone_id, {}).has(neighbor) if controller.drone.domain_model.onboard_arbitration else controller.drone.domain_model.known.has(neighbor)) else 1.0
				elif controller.drone.domain_model != null and controller.drone.domain_model.has_source("communications"):
					interest = 0.0 if controller.drone.domain_model.known.has(neighbor) else 1.0
				else:
					interest = float(not controller.grid_manager.visited_cells.has(neighbor))
			if controller.grid_manager.is_route_mission():
				interest = 0.0
			obs.append_array([1.0 if free else -1.0, interest])
		if controller.graph_observations:
			for i in range(controller.max_tracked_teammates):
				obs.append(1.0 if i < teammates.size() else 0.0)
		# Crossing the voxel face does not complete the first edge. Keep its
		# original anchor for both boundary distances and direction tokens.
		var cursor = controller._plan_origin if busy and not controller.published_plan.is_empty() else current_grid
		for axis in range(3):
			obs.append(float(mini(controller.grid_manager.grid_size[axis] - 1 - cursor[axis], controller.mpc_prediction_horizon)) / controller.mpc_prediction_horizon)
			obs.append(float(mini(cursor[axis], controller.mpc_prediction_horizon)) / controller.mpc_prediction_horizon)
		for i in range(controller.mpc_prediction_horizon):
			if controller.plan_cursor + i < controller.published_plan.size():
				var direction = controller.published_plan[controller.plan_cursor + i] - cursor
				obs.append_array([direction.x, direction.y, direction.z, 1.0 if i < controller.committed_count else -1.0])
				cursor = controller.published_plan[controller.plan_cursor + i]
			else:
				obs.append_array([0.0, 0.0, 0.0, 0.0])

	if controller.action_mode == "bounded_routes":
		for index in range(controller._categorical_action_count()):
			var offset = Vector3(controller._direction_sample(current_grid, index) - current_grid) / controller.ROUTE_STRIDE
			obs.append_array([offset.x, offset.y, offset.z])
	# Ages precede the action mask so adjacent policies can always read its final 27 bits.
	if controller.observation_ages:
		var own_age = int(domain.localization_age.get(controller.drone.drone_id, 0)) if domain != null and domain.active else 0
		obs.append(clampf(own_age / controller.OBSERVATION_AGE_SCALE_TICKS, 0.0, 1.0))
		for i in range(controller.max_tracked_teammates):
			var age = 1.0
			if i < teammates.size():
				age = float(domain.peer_observation_age(controller.drone.drone_id, teammates[i].drone_id)) / controller.OBSERVATION_AGE_SCALE_TICKS if domain != null else 0.0
			obs.append(clampf(age, 0.0, 1.0))
	if controller.action_mode == "adjacent26":
		for index in range(27):
			var destination = current_grid + controller._adjacent_offset(index)
			var available = index == 6 or controller._policy_adjacent_safe(current_grid, destination)
			obs.append(1.0 if available else 0.0)

	# Keep the observation shape stable.
	if obs.size() != expected_size:
		push_error(
			"Observation size mismatch: got %d, expected %d."
			% [obs.size(), expected_size]
		)

		if obs.size() > expected_size:
			obs.resize(expected_size)
		else:
			while obs.size() < expected_size:
				obs.append(0.0)

	controller._clearance_cache_enabled = false
	controller._clearance_states.clear()
	return {
		"obs": obs,
		"_metrics": controller._terminal_snapshot
	}
