extends RefCounted

# Exploratory simulation parameters. All draws use independent deterministic streams.
const VERSION := "exploratory_v8"
var onboard_arbitration := false
var local_frontiers: Dictionary = {}
var local_free: Dictionary = {}
var local_occupied: Dictionary = {}
var enabled := false
var active := false
const SOURCES := ["localization", "sensing", "communications", "motion", "wind", "map", "battery"]
var sources: Array = SOURCES.duplicate()
var clean_fraction := 0.2
var severity := 1.0
var map_family_override := "auto"
var empirical_profile: Dictionary = {}
var empirical_profile_hash := ""
var empirical_profile_path := ""
var battery_bias_bound := 0.04
var episode_seed := 1
var tick := 0
var vehicles: Dictionary = {}
var history: Dictionary = {}
var initial_states: Dictionary = {}
var estimates: Dictionary = {}
var localization_age: Dictionary = {}
var outbox: Dictionary = {}
var packets: Array = []
var known: Dictionary = {}
var frontiers: Dictionary = {}
var stats: Dictionary = {}
var age_histogram: Dictionary = {}
var disconnected_since: Dictionary = {}
var peer_seen: Dictionary = {}
var delivered_peers: Dictionary = {}
var false_obstacles: Dictionary = {}
var occupied_updates: Dictionary = {}
var estimated_occupied: Dictionary = {}
var free_capture: Dictionary = {}
var sent_free: Dictionary = {}
var assignment_packets: Array = []
var assignment_received: Dictionary = {}
var assignment_sent: Dictionary = {}
const FACES := [Vector3i.RIGHT, Vector3i.LEFT, Vector3i.UP, Vector3i.DOWN, Vector3i.BACK, Vector3i.FORWARD]

# Interactive overrides are opt-in. Headless training keeps its original contract.
var physical_wind_mps := -1.0
var live_mode := false
var live_strength: Dictionary = {}
var live_baseline: Dictionary = {}
const LIVE_FIELDS := {
	"localization": {"bias": Vector3.ZERO, "localization_loss": 0.0, "localization_period": 1.0},
	"sensing": {"radius_scale": 1.0, "miss": 0.0, "scan_period": 1.0, "mount": Vector3.ZERO, "fov_scale": 1.0, "false_hit": 0.0, "false_free": 0.0},
	"communications": {"link_delay": 0.0, "link_loss": 0.0},
	"motion": {"speed_scale": 1.0, "response_ticks": 0.0, "acceleration": 2500.0},
	"battery": {"energy_scale": 1.0, "payload_scale": 1.0, "temperature_scale": 1.0, "initial_charge": 1.0, "battery_bias": 0.0, "acceleration_energy": 0.0}
}

func apply_live_parameters() -> void:
	if not live_mode:
		return
	for id in live_baseline:
		var baseline: Dictionary = live_baseline[id]
		var vehicle: Dictionary = vehicles.get(id, {})
		for source in LIVE_FIELDS:
			var strength := float(live_strength.get(source, 1.0))
			for key in LIVE_FIELDS[source]:
				var nominal = LIVE_FIELDS[source][key]
				var value = baseline.get(key, nominal)
				if nominal is Vector3:
					vehicle[key] = Vector3(nominal).lerp(Vector3(value), strength)
				else:
					var scaled := lerpf(float(nominal), float(value), strength)
					vehicle[key] = roundi(scaled) if key in ["localization_period", "scan_period", "link_delay", "response_ticks"] else scaled

func has_source(source: String) -> bool:
	return active and sources.has(source)

func draw(channel: String, entity: int, step: int = 0) -> float:
	var r := RandomNumberGenerator.new()
	r.seed = hash("%d|%s|%d|%d" % [episode_seed, channel, entity, step])
	return r.randf()

func vector_draw(channel: String, entity: int, step: int) -> Vector3:
	return Vector3(draw(channel + "x", entity, step), draw(channel + "y", entity, step), draw(channel + "z", entity, step)) * 2.0 - Vector3.ONE

func load_empirical_profile(path: String) -> bool:
	var file := FileAccess.open(path, FileAccess.READ)
	if file == null:
		return false
	var parsed = JSON.parse_string(file.get_as_text())
	if not parsed is Dictionary or not parsed.get("rows") is Array or parsed.rows.is_empty():
		return false
	empirical_profile = parsed
	for row in parsed.rows:
		for vehicle in row.vehicles:
			battery_bias_bound = maxf(battery_bias_bound, absf(float(vehicle.get("battery_bias", 0.0))))
	empirical_profile_hash = FileAccess.get_sha256(path)
	empirical_profile_path = path
	return true

# A row represents a synchronized fleet trace. Sampling one row preserves
# correlations between vehicles and parameters.
func apply_empirical_parameters(count: int) -> void:
	if empirical_profile.is_empty():
		return
	var rows: Array = empirical_profile.rows
	var row: Dictionary = rows[mini(rows.size() - 1, int(draw("empirical_row", 0) * rows.size()))]
	var fields := {
		"radius_scale": "sensing", "miss": "sensing", "false_hit": "sensing",
		"false_free": "sensing", "scan_period": "sensing", "fov_scale": "sensing",
		"localization_loss": "localization", "localization_period": "localization",
		"link_delay": "communications", "link_loss": "communications",
		"speed_scale": "motion", "acceleration": "motion", "response_ticks": "motion",
		"energy_scale": "battery", "payload_scale": "battery", "temperature_scale": "battery",
		"acceleration_energy": "battery", "initial_charge": "battery", "battery_bias": "battery"
	}
	for id in range(mini(count, row.vehicles.size())):
		for key in row.vehicles[id]:
			if fields.has(key) and has_source(fields[key]):
				vehicles[id][key] = row.vehicles[id][key]

func reset(seed_value: int, episode: int, count: int) -> void:
	episode_seed = hash("%d:%d" % [seed_value, episode])
	tick = 0
	vehicles.clear()
	history.clear()
	initial_states.clear()
	age_histogram.clear()
	disconnected_since.clear()
	estimates.clear()
	localization_age.clear()
	local_frontiers.clear()
	local_free.clear()
	local_occupied.clear()
	outbox.clear()
	packets.clear()
	known.clear()
	frontiers.clear()
	peer_seen.clear()
	delivered_peers.clear()
	false_obstacles.clear()
	occupied_updates.clear()
	estimated_occupied.clear()
	free_capture.clear()
	sent_free.clear()
	assignment_packets.clear()
	assignment_received.clear()
	assignment_sent.clear()
	active = live_mode or (enabled and severity > 0.0 and clean_fraction < 1.0 and draw("clean_episode", 0) >= clean_fraction)
	stats = {"pose_samples": 0, "position_error_sum": 0.0, "wrong_cell_samples": 0,
		"max_localization_age": 0, "sensor_tests": 0, "missed_returns": 0,
		"false_occupied_returns": 0, "map_send_attempts": 0, "map_send_losses": 0,
		"peer_samples": 0, "peer_age_sum": 0, "max_peer_age": 0}
	if not active:
		return
	for id in range(count):
		outbox[id] = {}
		vehicles[id] = {
			"bias": vector_draw("bias", id, 0) * 0.18,
			"drift_phase": draw("drift", id) * TAU,
			"radius_scale": lerpf(0.82, 1.05, draw("range", id)),
			"miss": lerpf(0.0, 0.12, draw("miss", id)),
			"scan_period": 1 + mini(2, int(draw("cadence", id) * 3.0)),
			"mount": vector_draw("mount", id, 0) * 0.035,
			"fov_scale": lerpf(0.92, 1.08, draw("fov", id)),
			"false_hit": lerpf(0.0, 0.025, draw("false_hit", id)),
			"false_free": lerpf(0.0, 0.005, draw("false_free", id)),
			"localization_loss": lerpf(0.0, 0.06, draw("localization_loss", id)),
			"localization_period": 1 + mini(2, int(draw("localization_period", id) * 3.0)),
			"link_delay": mini(4, int(draw("delay", id) * 5.0)),
			"link_loss": lerpf(0.0, 0.08, draw("loss", id)),
			"speed_scale": lerpf(0.78, 1.08, draw("motion", id)),
			"acceleration": lerpf(1500.0, 3500.0, draw("acceleration", id)),
			"response_ticks": mini(2, int(draw("response", id) * 3.0)),
			"energy_scale": lerpf(0.85, 1.25, draw("energy", id)),
			"payload_scale": lerpf(0.95, 1.12, draw("payload", id)),
			"temperature_scale": lerpf(0.95, 1.1, draw("temperature", id)),
			"acceleration_energy": lerpf(0.05, 0.20, draw("acceleration_energy", id)),
			"initial_charge": lerpf(0.85, 1.0, draw("initial_charge", id)),
			"battery_bias": (draw("charge", id) - 0.5) * 0.04
		}


		# Interpolate exploratory vehicle parameters toward nominal values.
		# Discrete delays use nearest integer ticks.
		var v: Dictionary = vehicles[id]
		var strength := clampf(severity, 0.0, 1.5)
		for key in ["bias", "mount"]:
			v[key] = Vector3(v[key]) * strength
		for key in ["miss", "false_hit", "false_free", "localization_loss", "link_loss", "battery_bias"]:
			v[key] = float(v[key]) * strength
		for key in ["radius_scale", "fov_scale", "speed_scale", "energy_scale", "payload_scale", "temperature_scale", "initial_charge"]:
			v[key] = lerpf(1.0, float(v[key]), strength)
		for key in ["link_delay", "response_ticks"]:
			v[key] = roundi(float(v[key]) * strength)
		v.scan_period = 1 + roundi((int(v.scan_period) - 1) * strength)
		v.localization_period = 1 + roundi((int(v.localization_period) - 1) * strength)
	apply_empirical_parameters(count)
	if live_mode:
		live_baseline = vehicles.duplicate(true)
		apply_live_parameters()

func advance(roster: Array, grid: Node) -> void:
	if not active:
		if onboard_arbitration:
			var clean := {}
			for drone in roster:
				var nav = drone.get_node_or_null("Navigator")
				clean[drone.drone_id] = {"pos": drone.global_position, "vel": nav.velocity if nav else Vector3.ZERO}
			history[tick] = clean
			history.erase(tick - 32)
			tick += 1
		return
	deliver_maps(grid)
	peer_seen.clear()
	var snapshot := {}
	for drone in roster:
		var id: int = drone.drone_id
		publish_map(id)
		var nav = drone.get_node_or_null("Navigator")
		var truth_vel: Vector3 = nav.velocity if nav else Vector3.ZERO
		var lost := has_source("localization") and draw("pose_delivery", id, tick) < float(vehicles[id].localization_loss)
		if not has_source("localization"):
			estimates[id] = {"pos": drone.global_position, "vel": truth_vel}
			localization_age[id] = 0
		# A periodic estimator reset forces a fresh fix.
		elif not estimates.has(id) or tick % 600 == 0 or (not lost and tick % int(vehicles[id].localization_period) == 0):
			estimates[id] = {
				"pos": localization_fix(id, drone.global_position, tick),
				"vel": truth_vel + vector_draw("velocity", id, tick) * 0.12 * severity
			}
			localization_age[id] = 0
		else:
			localization_age[id] = int(localization_age.get(id, 0)) + 1
		# Sample true voxel clearance for evaluation only.
		if tick % 30 == 0:
			var half: float = grid.cell_size * 0.5
			for cell: Vector3i in grid.obstacle_cells:
				var center: Vector3 = grid.grid_to_world(cell)
				var nearest: Vector3 = drone.global_position.clamp(center - Vector3.ONE * half, center + Vector3.ONE * half)
				var distance: float = drone.global_position.distance_to(nearest)
				stats["min_true_voxel_clearance"] = minf(float(stats.get("min_true_voxel_clearance", INF)), distance)
		var estimate: Vector3 = estimates[id].pos
		stats["velocity_error_sum"] = float(stats.get("velocity_error_sum", 0.0)) + Vector3(estimates[id].vel).distance_to(truth_vel)
		stats["stale_pose_ticks"] = int(stats.get("stale_pose_ticks", 0)) + int(localization_age[id] > 0)
		stats.pose_samples += 1
		stats.position_error_sum += estimate.distance_to(drone.global_position)
		stats.wrong_cell_samples += int(grid.world_to_grid(estimate) != grid.world_to_grid(drone.global_position))
		stats.max_localization_age = maxi(stats.max_localization_age, localization_age[id])
		snapshot[id] = estimates[id].duplicate()
		snapshot[id]["fix_age"] = localization_age[id]
		var controller = drone.get_node_or_null("AIController3D")
		if controller:
			snapshot[id]["plan"] = controller.published_plan.duplicate()
			snapshot[id]["plan_cursor"] = controller.plan_cursor
			snapshot[id]["committed_count"] = controller.committed_count
		if not initial_states.has(id):
			initial_states[id] = snapshot[id].duplicate()
	if grid.get("mission") == "coverage" and not known.is_empty() and grid.has_method("get_coverage_percentage"):
		var estimate_ratio := coverage_estimate_without_truth(grid.grid_size)
		if estimate_ratio >= 0.95 and grid.get_coverage_percentage() < 95.0:
			stats["premature_estimated_completion_ticks"] = int(stats.get("premature_estimated_completion_ticks", 0)) + 1
	history[tick] = snapshot
	history.erase(tick - 32)
	tick += 1

# Only discovered free cells are transmitted. The central allocator receives
# batches after simulated delay; lost batches remain queued for retransmission.
func local_coverage(id: int, size: Vector3i) -> float:
	var volume := size.x * size.y * size.z
	return float(local_free.get(id, {}).size()) / maxi(1, volume - local_occupied.get(id, {}).size())

func _local_return(id: int, cell: Vector3i, free: bool, grid: Node) -> void:
	if not local_free.has(id):
		local_free[id] = {}
	if not local_occupied.has(id):
		local_occupied[id] = {}
	if not local_frontiers.has(id):
		local_frontiers[id] = {}
	var observed: Dictionary = local_free[id] if free else local_occupied[id]
	if observed.has(cell):
		return
	local_free[id].erase(cell)
	local_occupied[id].erase(cell)
	observed[cell] = tick
	local_frontiers[id].erase(cell)
	if grid == null:
		return
	for offset: Vector3i in FACES:
		var neighbor := cell + offset
		if not grid.is_within_bounds(neighbor) or local_free[id].has(neighbor) or local_occupied[id].has(neighbor):
			continue
		local_frontiers[id].erase(neighbor)
		for face: Vector3i in FACES:
			if local_free[id].has(neighbor + face):
				local_frontiers[id][neighbor] = grid.grid_to_world(neighbor)
				break

func record_discovery(id: int, cell: Vector3i, grid: Node = null) -> void:
	if onboard_arbitration:
		_local_return(id, cell, true, grid)
	if not has_source("communications"):
		if grid != null:
			accept_free_cell(cell, tick, grid)
		return
	if not has_source("communications") or not outbox.has(id) or known.has(cell):
		return
	outbox[id][cell] = tick

# A missed occupied return is inserted only into the estimated map. It never
# contributes to the independent verified coverage or discovery reward.
func detects_occupied(id: int, cell: Vector3i) -> bool:
	if not has_source("sensing") or not vehicles.has(id):
		return true
	var key := "%d:%d:%d" % [cell.x, cell.y, cell.z]
	return draw("false_free:" + key, id, tick) >= float(vehicles[id].false_free)

func record_false_free(id: int, cell: Vector3i, grid: Node = null) -> void:
	if onboard_arbitration and not detects_occupied(id, cell):
		_local_return(id, cell, true, grid)
	if has_source("sensing") and not has_source("communications") and grid != null:
		if not detects_occupied(id, cell):
			accept_free_cell(cell, tick, grid)
		return
	if not has_source("sensing") or not has_source("communications") or not outbox.has(id) or known.has(cell):
		return
	var key := "%d:%d:%d" % [cell.x, cell.y, cell.z]
	if not detects_occupied(id, cell):
		outbox[id][cell] = tick

func record_occupied(id: int, cell: Vector3i, grid: Node = null) -> void:
	if onboard_arbitration:
		_local_return(id, cell, false, grid)
	if not has_source("communications"):
		if grid != null:
			accept_occupied_cell(cell, tick)
		return
	if not has_source("communications") or not outbox.has(id):
		return
	if estimated_occupied.has(cell) and not outbox[id].has(cell):
		return
	# Deliver occupied observations through the same delayed map channel.
	outbox[id].erase(cell)
	occupied_updates[id] = occupied_updates.get(id, {})
	occupied_updates[id][cell] = tick

func accept_occupied_cell(cell: Vector3i, capture: int) -> void:
	if int(free_capture.get(cell, -1)) > capture or int(estimated_occupied.get(cell, -1)) > capture:
		return
	estimated_occupied[cell] = capture
	known.erase(cell)
	frontiers.erase(cell)

func publish_map(id: int) -> void:
	if not has_source("communications"):
		return
	var period := 2 + mini(4, int(draw("map_period", id) * 5.0))
	if tick % period != id % period or (outbox[id].is_empty() and occupied_updates.get(id, {}).is_empty()):
		return
	var p: Dictionary = vehicles[id]
	stats.map_send_attempts += 1
	var burst := draw("map_burst", id, floori(tick / 120.0)) < 0.12 and tick % 120 < 8
	if burst or draw("map_loss", id, tick) < float(p.link_loss):
		stats.map_send_losses += 1
		return
	var delay := int(p.link_delay) + int(draw("map_jitter", id, tick) * 3.0) + 1
	var packet := {"due": tick + delay, "cells": outbox[id].keys(),
		"occupied": occupied_updates.get(id, {}).keys(), "capture": tick,
		"session": episode_seed, "sender": id, "publication": tick,
		"free_ticks": outbox[id].duplicate(), "occupied_ticks": occupied_updates.get(id, {}).duplicate()}
	packets.append(packet)
	if draw("map_duplicate", id, tick) < 0.05 * severity:
		var duplicate := packet.duplicate(true)
		duplicate.due = int(packet.due) + 1
		packets.append(duplicate)
	for cell in outbox[id]:
		sent_free[cell] = tick
	outbox[id].clear()
	occupied_updates.erase(id)

func accept_free_cell(cell: Vector3i, capture: int, grid: Node) -> void:
	if int(estimated_occupied.get(cell, -1)) >= capture:
		return
	estimated_occupied.erase(cell)
	free_capture[cell] = maxi(int(free_capture.get(cell, -1)), capture)
	if known.has(cell):
		return
	known[cell] = true
	frontiers.erase(cell)
	for offset: Vector3i in FACES:
		var neighbor := cell + offset
		# Unknown cells are candidates. Their true occupancy is unavailable to the mapper.
		if grid.is_within_bounds(neighbor) and not known.has(neighbor) and not estimated_occupied.has(neighbor):
			frontiers[neighbor] = grid.grid_to_world(neighbor)

func deliver_maps(grid: Node) -> void:
	var pending: Array = []
	for packet: Dictionary in packets:
		# Packets cannot cross a reset or update the map after their TTL.
		if int(packet.get("session", -1)) != episode_seed or tick - int(packet.capture) > 24 or int(packet.capture) > tick:
			continue
		if int(packet.due) > tick:
			pending.append(packet)
			continue
		for cell: Vector3i in packet.get("occupied", []):
			var capture := int(packet.get("occupied_ticks", {}).get(cell, packet.capture))
			if capture <= int(packet.capture) and tick - capture <= 24:
				accept_occupied_cell(cell, capture)
		for cell: Vector3i in packet.cells:
			var capture := int(packet.get("free_ticks", {}).get(cell, packet.capture))
			if capture <= int(packet.capture) and tick - capture <= 24:
				accept_free_cell(cell, capture, grid)
		stats["last_map_delivery"] = {"publication": packet.capture, "receipt": tick, "sender": packet.get("sender", -1)}
	packets = pending

func coverage_estimate(total: int) -> float:
	return clampf(float(known.size()) / maxi(1, total), 0.0, 1.0)

func coverage_estimate_without_truth(size: Vector3i) -> float:
	var volume := maxi(1, size.x * size.y * size.z)
	var estimated_total := maxi(1, volume - estimated_occupied.size())
	return clampf(float(known.size()) / estimated_total, 0.0, 1.0)

func localization_fix(id: int, truth: Vector3, step: int) -> Vector3:
	var p: Dictionary = vehicles.get(id, {})
	if p.is_empty():
		return truth
	var reset_epoch := floori(step / 600.0)
	var age := step % 600
	var drift := Vector3(sin(age * 0.015 + p.drift_phase), 0.0, cos(age * 0.012 + p.drift_phase)) * 0.06
	drift += vector_draw("relocalization", id, reset_epoch) * 0.025
	var noise := vector_draw("localization", id, floori(step / 3.0)) * 0.025
	var frame_error := vector_draw("shared_frame", 0, reset_epoch) * 0.04
	return truth + Vector3(p.bias) + (drift + noise + frame_error) * severity

func estimated_position(id: int, truth: Vector3) -> Vector3:
	if not has_source("localization"):
		return truth
	return Vector3(estimates[id].pos) if estimates.has(id) else localization_fix(id, truth, tick)

func estimated_velocity(id: int, truth: Vector3) -> Vector3:
	if not has_source("localization") or not estimates.has(id):
		return truth
	return estimates[id].vel

func peer_observation_age(receiver: int, sender: int) -> int:
	if not active:
		return 0
	if not has_source("communications"):
		return int(localization_age.get(sender, 0))
	var packet: Dictionary = delivered_peers.get("%d:%d" % [receiver, sender], {})
	return maxi(0, tick - 1 - int(packet.get("tick", 0))) + int(packet.get("state", {}).get("fix_age", 0))

func _observe_age(key: String, age: int) -> void:
	if peer_seen.has(key):
		return
	peer_seen[key] = true
	stats.peer_samples += 1
	stats.peer_age_sum += age
	stats.max_peer_age = maxi(stats.max_peer_age, age)
	age_histogram[age] = int(age_histogram.get(age, 0)) + 1
	if age > 3:
		stats["peer_deadline_misses"] = int(stats.get("peer_deadline_misses", 0)) + 1
		if not disconnected_since.has(key):
			disconnected_since[key] = tick
	elif disconnected_since.has(key):
		stats["peer_reconnections"] = int(stats.get("peer_reconnections", 0)) + 1
		stats["max_recovery_ticks"] = maxi(int(stats.get("max_recovery_ticks", 0)), tick - int(disconnected_since[key]))
		disconnected_since.erase(key)

func age_percentile(fraction: float) -> int:
	var ages := age_histogram.keys()
	ages.sort()
	var count := 0
	for age in ages:
		count += int(age_histogram[age])
		if count >= fraction * int(stats.peer_samples):
			return int(age)
	return 0

func peer_state(receiver: int, sender: int, pos: Vector3, vel: Vector3) -> Dictionary:
	if not active:
		return {"pos": pos, "vel": vel}
	if not has_source("communications"):
		return {"pos": estimated_position(sender, pos), "vel": estimated_velocity(sender, vel)}
	var p: Dictionary = vehicles.get(receiver, {})
	if p.is_empty():
		return {"pos": pos, "vel": vel}
	# Recover the newest delivered packet from a bounded simulation-time history.
	var sample_tick := tick - 1 - int(p.link_delay)
	for attempt in range(24):
		if sample_tick < 0:
			break
		var burst := draw("burst", receiver * 100 + sender, floori(sample_tick / 120.0)) < 0.12 and sample_tick % 120 < 8
		if not burst and draw("packet", receiver * 100 + sender, sample_tick) >= float(p.link_loss):
			var snapshot: Dictionary = history.get(sample_tick, {})
			if snapshot.has(sender):
				var key := "%d:%d" % [receiver, sender]
				_observe_age(key, tick - 1 - sample_tick + int(snapshot[sender].get("fix_age", 0)))
				var previous: Dictionary = delivered_peers.get(key, {})
				if not previous.is_empty() and int(previous.tick) > sample_tick:
					return previous.state
				delivered_peers[key] = {"tick": sample_tick, "state": snapshot[sender].duplicate(true)}
				return delivered_peers[key].state
		sample_tick -= 1
	var link := "%d:%d" % [receiver, sender]
	if delivered_peers.has(link):
		_observe_age(link, peer_observation_age(receiver, sender))
		return delivered_peers[link].state
	# At startup the declared initial pose is available as a bootstrap estimate.
	var bootstrap: Vector3 = localization_fix(sender, pos, 0) if has_source("localization") else pos
	return initial_states.get(sender, {"pos": bootstrap, "vel": Vector3.ZERO})

# No live pose or bootstrap is supplied to an onboard receiver.
func onboard_peer(receiver: int, sender: int) -> Dictionary:
	if not active:
		var clean: Dictionary = history.get(tick - 1, {})
		return {"state": clean[sender], "age": 0} if clean.has(sender) else {}
	if not has_source("communications") or not initial_states.has(sender):
		return {}
	var state := peer_state(receiver, sender, Vector3.ZERO, Vector3.ZERO)
	var link := "%d:%d" % [receiver, sender]
	if not delivered_peers.has(link):
		return {}
	var age := peer_observation_age(receiver, sender)
	if age > 3:
		return {}
	return {"state": state, "age": age}

# The central allocator publishes assignments over the same simulated link.
# Vehicles retain only their latest delivered assignment until it expires.
func frontier_assignment(id: int, desired: Vector3) -> Vector3:
	if not has_source("communications") or not vehicles.has(id):
		return desired
	var pending: Array = []
	for packet: Dictionary in assignment_packets:
		if int(packet.session) != episode_seed or tick - int(packet.capture) > 24:
			continue
		if int(packet.due) > tick:
			pending.append(packet)
			continue
		var previous: Dictionary = assignment_received.get(packet.id, {})
		if previous.is_empty() or int(packet.capture) > int(previous.capture):
			assignment_received[packet.id] = packet
	assignment_packets = pending
	var last: Dictionary = assignment_sent.get(id, {})
	if last.is_empty() or last.target != desired or tick - int(last.capture) >= 4:
		assignment_sent[id] = {"target": desired, "capture": tick}
		var p: Dictionary = vehicles[id]
		var burst := draw("assignment_burst", id, floori(tick / 120.0)) < 0.12 and tick % 120 < 8
		if not burst and draw("assignment_loss", id, tick) >= float(p.link_loss):
			assignment_packets.append({"id": id, "target": desired, "session": episode_seed,
				"capture": tick, "due": tick + 1 + int(p.link_delay)})
		else:
			stats["assignment_losses"] = int(stats.get("assignment_losses", 0)) + 1
	var received: Dictionary = assignment_received.get(id, {})
	if received.is_empty() or tick - int(received.capture) > 24:
		return Vector3.INF
	return received.target

func sensor_origin(id: int, truth: Vector3) -> Vector3:
	if not has_source("sensing") or not vehicles.has(id):
		return truth
	return truth + Vector3(vehicles[id].mount)

func sensor_fov(id: int, nominal: float) -> float:
	if not has_source("sensing"):
		return nominal
	return nominal * float(vehicles.get(id, {}).get("fov_scale", 1.0))

func sensor_due(id: int) -> bool:
	if not has_source("sensing"):
		return true
	var p: Dictionary = vehicles.get(id, {})
	return p.is_empty() or tick % int(p.scan_period) == 0

func sensor_radius(id: int, nominal: float) -> float:
	if not has_source("sensing"):
		return nominal
	return nominal * float(vehicles.get(id, {}).get("radius_scale", 1.0))

func returns_cell(id: int, cell: Vector3i) -> bool:
	if not has_source("sensing"):
		return true
	var p: Dictionary = vehicles.get(id, {})
	if p.is_empty():
		return true
	# False occupied returns persist briefly, then a later scan can clear them.
	var key := "%d:%d:%d:%d" % [id, cell.x, cell.y, cell.z]
	stats.sensor_tests += 1
	if int(false_obstacles.get(key, -1)) > tick:
		return false
	false_obstacles.erase(key)
	if draw("miss:" + key, id, tick) < float(p.miss):
		stats.missed_returns += 1
		return false
	if draw("false_occupied:" + key, id, tick) < float(p.false_hit):
		stats.false_occupied_returns += 1
		false_obstacles[key] = tick + 30
		return false
	return true

func response_ticks(id: int) -> int:
	if not has_source("motion"):
		return 0
	return int(vehicles.get(id, {}).get("response_ticks", 0))

func speed_scale(id: int) -> float:
	if not has_source("motion"):
		return 1.0
	return float(vehicles.get(id, {}).get("speed_scale", 1.0))

func energy_scale(id: int, moving: bool, climbing: bool, position: Vector3 = Vector3.ZERO, direction: Vector3 = Vector3.ZERO, acceleration_fraction: float = 0.0) -> float:
	if not has_source("battery"):
		return 1.0
	var headwind := maxf(0.0, -wind_at(position, tick).dot(direction)) if moving else 0.0
	# Stationkeeping also requires thrust in wind. These are exploratory
	# dimensionless costs until platform power measurements are available.
	var wind_load := wind_at(position, tick).length() * (0.25 if not moving else 0.0)
	return float(vehicles.get(id, {}).get("energy_scale", 1.0)) * float(vehicles.get(id, {}).get("payload_scale", 1.0)) * float(vehicles.get(id, {}).get("temperature_scale", 1.0)) * (1.15 if moving else 1.0) * (1.15 if climbing else 1.0) * (1.0 + headwind + wind_load) * (1.0 + float(vehicles.get(id, {}).get("acceleration_energy", 0.0)) * clampf(acceleration_fraction, 0.0, 1.0))

func battery_estimate(id: int, ratio: float) -> float:
	if not has_source("battery"):
		return ratio
	return clampf(ratio + float(vehicles.get(id, {}).get("battery_bias", 0.0)), 0.0, 1.0)

func map_parameters() -> Dictionary:
	var strength := severity * (float(live_strength.get("map", 1.0)) if live_mode else 1.0)
	var family := "forest"
	if strength >= 0.5:
		var choice := draw("map_family", 0)
		family = "corridor" if choice < 0.25 else ("irregular" if choice < 0.5 else "forest")
	if map_family_override in ["forest", "corridor", "irregular"]:
		family = map_family_override
	return {
		"family": family,
		"corridor_half_width": lerpf(1.5, 3.5, draw("map_corridor", 0)),
		"count_scale": lerpf(1.0, lerpf(0.75, 1.25, draw("map_count", 0)), strength),
		"height_scale": lerpf(1.0, lerpf(0.85, 1.1, draw("map_height", 0)), strength),
		"width_scale": lerpf(1.0, lerpf(0.85, 1.15, draw("map_width", 0)), strength),
		"cluster_fraction": lerpf(0.0, 0.65, draw("map_cluster", 0)) * strength,
		"terrain_patches": roundi(mini(3, int(draw("map_terrain", 0) * 4.0)) * strength)
	}

# A smooth shared field in world coordinates. Values are fractions of nominal speed.
func wind_at(position: Vector3, step: int) -> Vector3:
	if not has_source("wind"):
		return Vector3.ZERO
	var phase := draw("wind_phase", 0) * TAU
	var t := float(step) * Engine.time_scale / float(Engine.physics_ticks_per_second)
	# Interactive wind is expressed in metres per second. The slider
	# specifies peak gust speed; the field varies between 60% and 100%.
	if live_mode or physical_wind_mps >= 0.0:
		var peak := float(live_strength.get("wind", 5.0)) if live_mode else physical_wind_mps
		var interval := floori(t / 4.0)
		var blend := smoothstep(0.0, 0.5, fposmod(t, 4.0))
		var previous := draw("strong_wind_direction", 0, interval - 1) * TAU
		var next := draw("strong_wind_direction", 0, interval) * TAU
		var angle := lerp_angle(previous, next, blend)
		var gust_factor := 0.8 + 0.2 * sin(t * 2.0 + phase + position.x * 0.03)
		return Vector3(cos(angle), 0.0, sin(angle)) * peak * gust_factor
	var gust := sin(t * 0.7 + position.x * 0.16 + phase)
	# A traveling, spatially bounded gust supplements the persistent field.
	# Its center is shared by all vehicles and depends only on the episode.
	var center := Vector2(8.0 + 5.0 * sin(t * 0.11 + phase), 8.0 + 5.0 * cos(t * 0.09 + phase))
	var radius_sq := Vector2(position.x, position.z).distance_squared_to(center)
	var envelope := exp(-radius_sq / 32.0) * sin(t * 0.8 + phase)
	return severity * (float(live_strength.get("wind", 1.0)) if live_mode else 1.0) * Vector3(
		(2.0 * draw("wind_x", 0) - 1.0) * 0.06 + gust * 0.035 + envelope * 0.025,
		0.0,
		(2.0 * draw("wind_z", 0) - 1.0) * 0.06 + cos(t * 0.53 + position.z * 0.19 + phase) * 0.035
	)

func motion_step(position: Vector3, target: Vector3, speed: float, base_speed: float, id: int, step: int, delta: float) -> Dictionary:
	var offset := target - position
	var distance := offset.length()
	if distance < 0.000001:
		return {"position": target, "speed": 0.0}
	var direction := offset / distance
	var p: Dictionary = vehicles.get(id, {})
	var wind := wind_at(position, step)
	if not has_source("motion"):
		var travel := base_speed * clampf(1.0 + wind.dot(direction), 0.85, 1.15) * delta
		return {"position": position.move_toward(target, travel), "speed": 0.0}
	var acceleration := float(p.get("acceleration", 2500.0))
	var desired := minf(base_speed * clampf(1.0 + wind.dot(direction), 0.85, 1.15), sqrt(2.0 * acceleration * distance))
	var next_speed := move_toward(speed, desired, acceleration * delta)
	var next_pos := position.move_toward(target, next_speed * delta)
	return {"position": next_pos, "speed": 0.0 if next_pos == target else next_speed}


func initial_charge(id: int) -> float:
	if not has_source("battery"):
		return 1.0
	return float(vehicles.get(id, {}).get("initial_charge", 1.0))

func episode_record() -> Dictionary:
	if not enabled:
		return {}
	if not active:
		return {"version": VERSION, "seed": episode_seed, "active": false, "sources": sources}
	var resolved := {}
	for id in vehicles:
		var parameters: Dictionary = vehicles[id].duplicate()
		for key in ["bias", "mount"]:
			var v: Vector3 = parameters[key]
			parameters[key] = [v.x, v.y, v.z]
		resolved[str(id)] = parameters
	return {"version": VERSION, "seed": episode_seed, "active": true, "sources": sources, "severity": severity, "profile": "empirical" if not empirical_profile.is_empty() else ("stress" if severity > 1.0 else "exploratory"), "profile_sha256": empirical_profile_hash,
		"map": map_parameters() if has_source("map") else {}, "vehicles": resolved}

func diagnostics() -> Dictionary:
	if not active:
		return {}
	var result := stats.duplicate()
	result["mean_position_error"] = float(stats.position_error_sum) / maxi(1, int(stats.pose_samples))
	result["mean_velocity_error"] = float(stats.get("velocity_error_sum", 0.0)) / maxi(1, int(stats.pose_samples))
	result["stale_pose_fraction"] = float(stats.get("stale_pose_ticks", 0)) / maxi(1, int(stats.pose_samples))
	result["wrong_cell_rate"] = float(stats.wrong_cell_samples) / maxi(1, int(stats.pose_samples))
	result["p95_peer_age_ticks"] = age_percentile(0.95)
	result["p99_peer_age_ticks"] = age_percentile(0.99)
	result["mean_peer_age_ticks"] = float(stats.peer_age_sum) / maxi(1, int(stats.peer_samples))
	result["pending_map_cells"] = 0
	for cells in outbox.values():
		result.pending_map_cells += cells.size()
	return result
