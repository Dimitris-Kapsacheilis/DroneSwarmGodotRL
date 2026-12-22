extends RefCounted

const Geometry = preload("res://scripts/adjacent_joint_geometry.gd")
var ages: Dictionary = {}
var raw_conflicts := 0
var predicted_boxes := 0
var predicted_box_only := 0
var denied_same_cell := 0
var denied_center := 0
var denied_box := 0
var denied_box_only := 0
var denied_infeasible := 0
var denials := 0
var selected_moves := 0
var valid_requests := 0
var infeasible := 0
var decisions := 0
var deadlocks := 0
var differences := 0
var minimum_distance := INF
var seed_value := 0
var last_signature := ""
var repeated := 0
var trace_limit := 0
var events: Array = []
var pending_event: Dictionary = {}

func reset_episode() -> void:
	ages.clear()
	raw_conflicts = 0
	predicted_boxes = 0
	predicted_box_only = 0
	denied_same_cell = 0
	denied_center = 0
	denied_box = 0
	denied_box_only = 0
	denied_infeasible = 0
	denials = 0
	selected_moves = 0
	valid_requests = 0
	infeasible = 0
	decisions = 0
	deadlocks = 0
	differences = 0
	minimum_distance = INF
	last_signature = ""
	repeated = 0
	events.clear()
	pending_event.clear()

func shapes(drone: Node3D) -> Array:
	var result := []
	for entry in [["CollisionShape3D", "body"], ["Bumper/CollisionShape3D", "bumper"]]:
		var shape := drone.get_node_or_null(entry[0]) as CollisionShape3D
		if not shape or shape.disabled or not shape.shape is BoxShape3D:
			return []
		var basis: Basis = shape.global_basis
		var scale := basis.get_scale()
		if not basis.is_equal_approx(Basis.from_scale(scale)) or scale.x <= 0 or scale.y <= 0 or scale.z <= 0:
			return []
		result.append({"kind": entry[1], "offset": shape.global_position - drone.global_position,
			"half": (shape.shape as BoxShape3D).size * scale * 0.5})
	return result

func check_paths(paths: Array, shapes_list: Array, grid: Node) -> Dictionary:
	var conflict := false
	var boxes := 0
	var box_only := 0
	var same_cell := false
	var center := false
	var closest := INF
	for i in range(paths.size()):
		for j in range(i + 1, paths.size()):
			for tick in range(paths[i].size() - 1):
				var a0: Vector3 = paths[i][tick]
				var a1: Vector3 = paths[i][tick + 1]
				var b0: Vector3 = paths[j][tick]
				var b1: Vector3 = paths[j][tick + 1]
				var pair := Geometry.pair_interval(a0, a1, b0, b1, shapes_list[i], shapes_list[j],
					grid.world_to_grid(a1) == grid.world_to_grid(b1))
				conflict = conflict or pair.conflict
				boxes += int(pair.box)
				box_only += int(pair.box and not pair.same_cell and not pair.center)
				same_cell = same_cell or pair.same_cell
				center = center or pair.center
				closest = minf(closest, pair.minimum_distance)
	return {"conflict": conflict, "boxes": boxes, "box_only": box_only,
		"same_cell": same_cell, "center": center, "closest": closest}

func dispatch(agents: Array, actions: Array, swarm: Node, grid: Node, mode: String) -> void:
	var roster: Array = swarm.drones.duplicate()
	roster.sort_custom(func(a, b): return a.drone_id < b.drone_id)
	var requests := {}
	for i in range(agents.size()):
		requests[agents[i].drone.drone_id] = actions[i]
	var records := []
	var shape_list := []
	var tick_distance := 0.0
	for drone in roster:
		var controller = drone.get_node("AIController3D")
		var nav = drone.get_node("Navigator")
		var shape := shapes(drone)
		if shape.is_empty():
			if mode == "enforce":
				stop_infeasible(swarm, "unsupported geometry")
				return
		shape_list.append(shape)
		var ready: bool = controller.is_ready_for_decision() and requests.has(drone.drone_id)
		var proposal: Dictionary = controller.adjacent_proposal(requests[drone.drone_id]) if ready else {}
		var targets: Array = nav.current_path.duplicate() if nav.has_target else []
		tick_distance = nav.flight_speed * Engine.time_scale / Engine.physics_ticks_per_second
		records.append({"id": drone.drone_id, "controller": controller, "start": drone.global_position,
			"ready": ready, "proposal": proposal, "targets": targets, "distance": nav.flight_speed * Engine.time_scale / Engine.physics_ticks_per_second})
	if shape_list.any(func(s): return s.is_empty()):
		for i in range(agents.size()):
			if agents[i].is_ready_for_decision():
				var proposal: Dictionary = {}
				for rec in records:
					if rec.id == agents[i].drone.drone_id:
						proposal = rec.proposal
						break
				agents[i].set_action(actions[i], proposal.get("values"))
		return
	if trace_limit > 0 and not pending_event.is_empty():
		finish_trace(swarm)
	var movers := []
	var horizon := 2
	for i in range(records.size()):
		var rec: Dictionary = records[i]
		var prop: Dictionary = rec.proposal
		if rec.ready and prop.get("valid", false) and not prop.get("hold", false):
			movers.append(i)
			if rec.distance > 0.0:
				horizon = maxi(horizon, ceili(Vector3(rec.start).distance_to(prop.end) / rec.distance))
		if not rec.targets.is_empty() and rec.distance > 0:
			var distance_left := 0.0
			var cursor: Vector3 = rec.start
			for target: Vector3 in rec.targets:
				distance_left += cursor.distance_to(target)
				cursor = target
			horizon = maxi(horizon, ceili(distance_left / rec.distance) + rec.targets.size())
	for rec in records:
		if rec.ready and (not rec.proposal.get("valid", false) or rec.proposal.get("hold", false)):
			ages.erase(rec.id)
			if mode == "enforce":
				rec.controller.joint_denial_streak = 0
	valid_requests += movers.size()
	var best := -1
	var best_score := -1
	var best_tie := -1
	var raw: Dictionary = {}
	var selected_paths := []
	for mask in range(1 << movers.size()):
		var paths := []
		for i in range(records.size()):
			var rec: Dictionary = records[i]
			var targets: Array = rec.targets
			var bit := movers.find(i)
			if bit >= 0 and (mask & (1 << bit)):
				targets = [rec.proposal.end]
			paths.append(Geometry.predict(rec.start, targets, rec.distance, horizon))
		var result := check_paths(paths, shape_list, grid)
		if mask == (1 << movers.size()) - 1:
			raw = result
		if result.conflict:
			continue
		var rank := score_mask(mask, movers, records, roster.size())
		var score: int = rank[0]
		var tie: int = rank[1]
		if score > best_score or (score == best_score and tie > best_tie):
			best = mask
			best_score = score
			best_tie = tie
			selected_paths = paths
	if trace_limit > 0 and events.size() < trace_limit:
		var rows := []
		for rec in records:
			var controller = rec.controller
			var nav = controller.navigator
			var row := {"id": rec.id, "before": [rec.start.x, rec.start.y, rec.start.z],
				"velocity": [nav.velocity.x, nav.velocity.y, nav.velocity.z],
				"request": requests.get(rec.id), "ready": rec.ready,
				"reason": "busy" if not rec.ready else rec.proposal.get("reason", "malformed"),
				"targets": []}
			for target in rec.targets:
				row.targets.append([target.x, target.y, target.z])
			if rec.ready:
				row["mask"] = controller.get_obs()["obs"].slice(-27)
			rows.append(row)
		var serialized_paths := []
		for path in selected_paths:
			var points := []
			for point: Vector3 in path:
				points.append([point.x, point.y, point.z])
			serialized_paths.append(points)
		pending_event = {"frame": Engine.get_physics_frames(), "agents": rows, "selected_paths": serialized_paths,
			"raw_conflict": raw.get("conflict", false), "box_conflicts": raw.get("boxes", 0), "mask": best}
	decisions += 1
	raw_conflicts += int(raw.get("conflict", false))
	predicted_boxes += int(raw.get("boxes", 0))
	predicted_box_only += int(raw.get("box_only", 0))
	minimum_distance = minf(minimum_distance, float(raw.get("closest", INF)))
	if best < 0:
		if not pending_event.is_empty():
			pending_event["coordinated_stop"] = true
			for i in movers:
				pending_event.agents[i]["granted"] = false
				pending_event.agents[i]["denial_causes"] = {"infeasible": true}
		var stops := []
		for rec in records:
			stops.append(Geometry.predict(rec.start, [], tick_distance, horizon))
		if check_paths(stops, shape_list, grid).conflict:
			if mode == "enforce":
				denials += movers.size()
				denied_infeasible += movers.size()
				stop_infeasible(swarm, "no safe coordinated stop")
				return
			infeasible += 1
		elif mode == "enforce":
			for drone in roster:
				var nav = drone.get_node("Navigator")
				if nav.has_target:
					nav.cancel_current_target(true)
		# No requested move is granted when commitments must be withdrawn.
	var signature := ""
	for i in movers:
		signature += str(records[i].id) + ":" + str(records[i].proposal.get("end")) + "|"
	repeated = repeated + 1 if signature == last_signature and raw.get("conflict", false) else 0
	last_signature = signature
	if repeated == 2:
		deadlocks += 1
	for bit in range(movers.size()):
		var rec: Dictionary = records[movers[bit]]
		var granted: bool = best >= 0 and bool(best & (1 << bit))
		var id: int = rec.id
		if not pending_event.is_empty():
			pending_event.agents[movers[bit]]["granted"] = granted
		ages[id] = 0 if granted else int(ages.get(id, 0)) + 1
		if not granted:
			denials += 1
			if best < 0:
				denied_infeasible += 1
			else:
				var hypothetical: Array = selected_paths.duplicate(true)
				hypothetical[movers[bit]] = Geometry.predict(rec.start, [rec.proposal.end], rec.distance, horizon)
				var reason := check_paths(hypothetical, shape_list, grid)
				if not pending_event.is_empty():
					pending_event.agents[movers[bit]]["denial_causes"] = {
						"same_cell": reason.same_cell, "center": reason.center, "box": reason.boxes > 0}
				denied_same_cell += int(reason.same_cell)
				denied_center += int(reason.center)
				denied_box += int(reason.boxes > 0)
				denied_box_only += int(reason.boxes > 0 and not reason.same_cell and not reason.center)
		else:
			selected_moves += 1
		if granted != bool(rec.proposal.get("legacy_valid", false)):
			differences += 1
		rec.controller.joint_wait = not granted
		if granted and mode == "enforce":
			rec.controller.joint_denial_streak = 0
	for i in range(agents.size()):
		if agents[i].is_ready_for_decision():
			var proposal: Dictionary = {}
			for rec in records:
				if rec.id == agents[i].drone.drone_id:
					proposal = rec.proposal
					break
			agents[i].set_action(actions[i], proposal.get("values"))
	for rec in records:
		rec.controller.joint_wait = false

# Called before Navigators move. A changed commitment is checked as a complete set.
func revalidate(swarm: Node, grid: Node) -> void:
	var paths := []
	var stops := []
	var geometry := []
	for drone in swarm.drones:
		var nav = drone.get_node("Navigator")
		var shape := shapes(drone)
		if shape.is_empty():
			stop_infeasible(swarm, "unsupported geometry")
			return
		geometry.append(shape)
		var distance: float = nav.flight_speed * Engine.time_scale / Engine.physics_ticks_per_second
		var targets: Array = nav.current_path if nav.has_target else []
		var ticks := maxi(2, ceili(drone.global_position.distance_to(targets.back()) / maxf(distance, 0.000001))) if not targets.is_empty() else 2
		paths.append(Geometry.predict(drone.global_position, targets, distance, ticks))
		stops.append(Geometry.predict(drone.global_position, [], distance, ticks))
	# Paths with different lengths must be extended at their destinations.
	var blocked := false
	for drone in swarm.drones:
		var nav = drone.get_node("Navigator")
		var controller = drone.get_node("AIController3D")
		if nav.has_target:
			var start: Vector3 = drone.global_position
			var target: Vector3 = nav.current_target_pos
			if not grid.is_straight_path_safe(nav._edge_start, grid.world_to_grid(target), controller.penalize_nfz_entry_in_simulation):
				blocked = true
			if controller._evaluate_dynamic_clearance(start, target, 0, controller._get_obstacles(), []).y < 0:
				blocked = true
	var longest := 0
	for path in paths:
		longest = maxi(longest, path.size())
	for i in range(paths.size()):
		while paths[i].size() < longest:
			paths[i].append(paths[i].back())
			stops[i].append(stops[i].back())
	if not blocked and not check_paths(paths, geometry, grid).conflict:
		return
	if check_paths(stops, geometry, grid).conflict:
		stop_infeasible(swarm, "no safe coordinated stop")
		return
	for drone in swarm.drones:
		var nav = drone.get_node("Navigator")
		if nav.has_target:
			nav.cancel_current_target(true)

func stop_infeasible(swarm: Node, reason: String) -> void:
	infeasible += 1
	for drone in swarm.drones:
		var nav = drone.get_node("Navigator")
		if nav.has_target:
			nav.cancel_current_target(true)
	swarm.trigger_swarm_failure("Safety infeasible: " + reason)


func finish_trace(swarm: Node) -> void:
	if pending_event.is_empty():
		return
	var after := []
	var roster: Array = swarm.drones.duplicate()
	roster.sort_custom(func(a, b): return a.drone_id < b.drone_id)
	for i in range(roster.size()):
		var drone = roster[i]
		var pos: Vector3 = drone.global_position
		var before: Array = pending_event.agents[i].before
		var velocity: Vector3 = drone.get_node("Navigator").velocity
		after.append({"id": drone.drone_id, "position": [pos.x, pos.y, pos.z],
			"displacement": [pos.x - before[0], pos.y - before[1], pos.z - before[2]],
			"velocity": [velocity.x, velocity.y, velocity.z]})
	pending_event["after"] = after
	events.append(pending_event)
	pending_event = {}


func score_mask(mask: int, movers: Array, records: Array, roster_size: int) -> Array:
	var score := 0
	var tie := 0
	for bit in range(movers.size()):
		if mask & (1 << bit):
			var id: int = records[movers[bit]].id
			score += 1 + int(ages.get(id, 0))
			tie += 1 << posmod(id - seed_value - decisions, roster_size)
	return [score, tie]
