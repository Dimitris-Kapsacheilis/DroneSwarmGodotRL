extends RefCounted

## Stateless helpers. The controller owns all simulation state.

static func required_clearance(controller, step_index: int) -> float:
	var fraction = float(step_index + 1) / maxi(controller.mpc_prediction_horizon, 1)
	return minf(controller.mpc_base_clearance + fraction * 0.15, controller.mpc_max_clearance)

static func _evaluate_dynamic_clearance(controller, 
	drone_start: Vector3,
	drone_end: Vector3,
	trajectory_index: int,
	obstacles: Array,
	teammates: Array,
	duration_override: float = -1.0,
	clearance_override: float = -1.0
) -> Vector2:
	# X is the closest absolute distance for diagnostics. Y is the smallest
	# signed margin relative to each hazard's own threshold, used by both
	# observations and the planner.
	var minimum = Vector2(INF, 1.0)
	# Forecast over the time required to traverse this edge. The simulator
	# rounds arrival to a physics tick and dispatches at a decision boundary.
	var tick = maxf(Engine.time_scale / Engine.physics_ticks_per_second, 0.000001)
	var speed = maxf(controller.navigator.effective_speed(), 0.001)
	var travel_ticks = maxf(1.0, ceilf(drone_start.distance_to(drone_end) / speed / tick))
	var segment_seconds = duration_override if duration_override >= 0.0 else travel_ticks * tick
	var stride = ceilf(travel_ticks / maxi(controller._decision_ticks, 1)) * maxi(controller._decision_ticks, 1)
	var segment_start_time = trajectory_index * stride * tick

	# Clearance is measured from the hazard surface to the drone center.
	# Never allow a configured margin smaller than the drone's envelope.
	var base = maxf(controller.safety_drone_radius, clearance_override if clearance_override >= 0.0 else controller.required_clearance(trajectory_index))
	var frame = Engine.get_physics_frames()
	if frame != controller._clearance_frame or not controller._clearance_cache_enabled:
		controller._clearance_frame = frame
		controller._clearance_states.clear()
	var own_velocity = controller._get_drone_velocity()
	for body: Node3D in obstacles + teammates:
		var id = body.get_instance_id()
		if not controller._clearance_states.has(id):
			controller._clearance_states[id] = [body.global_position, controller._extract_velocity(body)]
		var state: Array = controller._clearance_states[id]
		var body_position: Vector3 = state[0]
		var velocity: Vector3 = state[1]
		var required = base
		if teammates.has(body):
			var towards = controller.drone.global_position.direction_to(body_position)
			var closing_speed = towards.dot(own_velocity - velocity)
			required = maxf(controller.safety_drone_radius, minf(base + clampf(closing_speed * 0.03, 0.0, 0.15), controller.mpc_max_clearance))
		# Relative linear motion makes the whole time interval a single
		# segment in the body's current frame. Wildlife orientation is held
		# fixed during the forecast.
		var relative_start = drone_start - velocity * segment_start_time
		var relative_end = drone_end - velocity * (segment_start_time + segment_seconds)
		var nearest_center = Geometry3D.get_closest_point_to_segment(body_position, relative_start, relative_end)
		var closest = nearest_center.distance_to(body_position)
		var tag = body.get_node_or_null("ObstacleTag")
		var extent = maxf(0.0, float(tag.get("bounding_radius"))) if tag is ObstacleTag else 0.0
		var acceleration_pad = 0.0
		var rotating = false
		if tag is ObstacleTag:
			# Bound departure from the constant-velocity forecast. For a turning
			# body the current oriented surface is unsafe to extrapolate, so use
			# its declared enclosing sphere throughout the interval.
			var end_time = segment_start_time + segment_seconds
			# Measurements can spike on spawn or discontinuous motion. Bound the
			# heuristic so a single sample cannot veto the entire map.
			var measured_acceleration = minf(tag.estimated_acceleration.length(), 10.0)
			acceleration_pad = minf(3.0, 0.5 * measured_acceleration * end_time * end_time)
			rotating = tag.angular_speed * end_time > 0.0001
		if body.has_method("segment_surface_distance") and not rotating:
			# Without a declared bound, always query the actual shape.
			if tag == null or closest < extent + required + 3.0:
				closest = body.segment_surface_distance(relative_start, relative_end)
			else:
				closest = maxf(0.0, closest - extent)
		else:
			# Generic tagged bodies use their conservative bounding sphere.
			closest = maxf(0.0, closest - extent)
		minimum.x = minf(minimum.x, closest)
		var margin = (closest - required - acceleration_pad) / maxf(required, 0.001)
		# Allow an already close drone to move away from a stationary hazard.
		if drone_start.distance_to(body_position) < required and velocity.is_zero_approx() and acceleration_pad <= 0.0 and not rotating:
			var away = drone_end - drone_start
			if away.dot(drone_start - body_position) > 0.0:
				margin = maxf(margin, 0.0)
		minimum.y = minf(minimum.y, margin)
	return minimum
