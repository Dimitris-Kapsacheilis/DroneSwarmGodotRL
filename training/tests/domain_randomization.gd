extends SceneTree

const Domain = preload("res://scripts/domain_randomization.gd")
const Navigator = preload("res://scripts/navigator.gd")

class Vehicle extends Node3D:
	var drone_id := 0
	var domain_model

class ControllerStub extends Node:
	var adjacent_safety := "legacy"
	var published_plan: Array = [Vector3i(1, 0, 0)]
	var plan_cursor := 0
	var committed_count := 1

class GridStub extends Node:
	var cell_size := 1.0
	var obstacle_cells: Dictionary = {}
	func is_within_bounds(cell: Vector3i) -> bool:
		return is_cell_strictly_free(cell)
	func is_cell_strictly_free(cell: Vector3i) -> bool:
		return cell.x >= 0 and cell.y >= 0 and cell.z >= 0 and cell.x < 4 and cell.y < 4 and cell.z < 4
	func world_to_grid(pos: Vector3) -> Vector3i:
		return Vector3i(pos.floor())
	func grid_to_world(cell: Vector3i) -> Vector3:
		return Vector3(cell) + Vector3.ONE * 0.5

class PolicyGrid extends "res://scripts/grid_manager.gd":
	var policy_model
	func _domain_model():
		return policy_model

var failures := 0

func check(condition: bool, message: String) -> void:
	if not condition:
		failures += 1
		push_error(message)

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var model = Domain.new()
	model.reset(42, 1, 3)
	check(model.estimated_position(0, Vector3.ONE) == Vector3.ONE, "Disabled localization")
	check(model.sensor_radius(0, 3.0) == 3.0 and model.speed_scale(0) == 1.0, "Disabled sensor and motion")
	check(model.energy_scale(0, true, true) == 1.0, "Disabled energy")
	model.enabled = true
	model.clean_fraction = 0.0
	model.reset(42, 1, 3)
	var record: Dictionary = model.episode_record()
	var other = Domain.new()
	other.enabled = true
	other.clean_fraction = 0.0
	other.reset(42, 1, 3)
	check(record == other.episode_record(), "Same seed must reproduce parameters")
	other.reset(42, 2, 3)
	check(record != other.episode_record(), "Episode must change parameters")
	check(model.speed_scale(0) >= 0.78 and model.speed_scale(0) <= 1.08, "Speed bounds")
	check(model.sensor_radius(0, 3.0) >= 2.46 and model.sensor_radius(0, 3.0) <= 3.15, "Range bounds")
	check(model.initial_charge(0) >= 0.85 and model.initial_charge(0) <= 1.0, "Charge bounds")
	check(model.energy_scale(0, true, true) > model.energy_scale(0, false, false), "Climb energy")
	check(model.energy_scale(0, true, false, Vector3.ZERO, Vector3.ZERO, 1.0) > model.energy_scale(0, true, false), "Acceleration energy")
	check(model.wind_at(Vector3.ZERO, 1) != model.wind_at(Vector3(10, 0, 10), 100), "Wind varies in space and time")

	var vehicle := Vehicle.new()
	root.add_child(vehicle)
	var controller := ControllerStub.new()
	controller.name = "AIController3D"
	vehicle.add_child(controller)
	var grid := GridStub.new()
	root.add_child(grid)
	model.tick = 30
	model.packets = [
		{"session": model.episode_seed + 1, "capture": 30, "due": 30, "cells": [Vector3i(0, 0, 0)]},
		{"session": model.episode_seed, "capture": 1, "due": 30, "cells": [Vector3i(1, 0, 0)]},
		{"session": model.episode_seed, "capture": 29, "due": 30, "cells": [Vector3i(2, 0, 0)]},
	]
	model.deliver_maps(grid)
	check(not model.known.has(Vector3i(0, 0, 0)) and not model.known.has(Vector3i(1, 0, 0)), "Reject old and cross-session map packets")
	check(model.known.has(Vector3i(2, 0, 0)), "Deliver current map packet")
	var stale_cell := Vector3i(3, 0, 0)
	model.packets = [
		{"session": model.episode_seed, "capture": 31, "due": 31, "cells": [stale_cell]},
		{"session": model.episode_seed, "capture": 30, "due": 30, "cells": [stale_cell],
			"free_ticks": {stale_cell: 2}, "occupied": [stale_cell], "occupied_ticks": {stale_cell: 31}},
	]
	model.deliver_maps(grid)
	check(model.packets.is_empty() and not model.known.has(stale_cell) and not model.estimated_occupied.has(stale_cell), "Reject future packets and invalid cell timestamps")
	var before_reset: Vector3 = model.localization_fix(0, Vector3.ZERO, 599)
	var after_reset: Vector3 = model.localization_fix(0, Vector3.ZERO, 600)
	var fix_boundary := Vector3.ONE - (before_reset + after_reset) * 0.5
	check(grid.world_to_grid(fix_boundary + before_reset) != grid.world_to_grid(fix_boundary + after_reset), "Relocalization updates cell at a boundary")
	check(after_reset != model.localization_fix(1, Vector3.ZERO, 600) and after_reset == model.localization_fix(0, Vector3.ZERO, 600), "Repeatable relocalization")
	model.tick = 0
	var nav = Navigator.new()
	nav.drone = vehicle
	nav.domain_model = model
	var target := Vector3(1, 1, 1)
	var path: Array = nav.predict_path(Vector3.ZERO, [target], 1800, 1)
	var cursor := Vector3.ZERO
	var speed := 0.0
	var air_velocity := Vector3.ZERO
	var rotor_state: Dictionary = nav.rotor_snapshot()
	var arrived := false
	for step in range(1800):
		if arrived:
			var held: Dictionary = nav.hold_dynamics(cursor, target, step + 1, 1.0 / 60.0, air_velocity, Vector3.ZERO, Vector3.INF, rotor_state)
			cursor = held.position
			air_velocity = held.air_velocity
		elif step < model.response_ticks(0):
			var held: Dictionary = nav.hold_dynamics(cursor, Vector3.ZERO, step + 1, 1.0 / 60.0, air_velocity, Vector3.ZERO, Vector3.INF, rotor_state)
			cursor = held.position
			air_velocity = held.air_velocity
		else:
			var result: Dictionary = nav.domain_motion_step(cursor, target, speed, step + 1, 1.0 / 60.0, air_velocity, Vector3.ZERO, Vector3.INF, rotor_state)
			cursor = result.position
			speed = result.speed
			air_velocity = result.air_velocity
			arrived = cursor == target
		check(cursor.is_equal_approx(path[step + 1]), "Prediction differs from execution at %d: %s vs %s (dt=%s)" % [step, cursor, path[step + 1], Engine.time_scale / Engine.physics_ticks_per_second])
	check(arrived, "Motion should reach target")
	# A crosswind toward a blocked neighboring cell must be rejected.
	var real_grid := GridManager.new()
	real_grid.grid_size = Vector3i(4, 4, 4)
	real_grid.cell_size = 1.0
	real_grid.obstacle_cells[Vector3i(0, 0, 1)] = true
	nav.grid_manager = real_grid
	nav.flight_speed = 0.1
	var boundary := Vector3(0.5, 0.5, 0.999999)
	var aim := Vector3(2.5, 0.5, 0.999999)
	var wind_tick := 0
	for k in range(600):
		if model.wind_at(boundary, k).z > 0.02:
			wind_tick = k
			break
	var guarded: Dictionary = nav.domain_motion_step(boundary, aim, 0.1, wind_tick, 1.0)
	check(guarded.position.z < 1.0, "Crosswind cannot enter blocked neighboring cell")
	check(guarded.position != aim, "Rejected drift cannot claim arrival")
	var outer := Vector3(0.5, 0.5, 3.999999)
	var outer_step: Dictionary = nav.domain_motion_step(outer, Vector3(2.5, 0.5, outer.z), 0.1, wind_tick, 1.0)
	check(outer_step.position.z < 4.0, "Crosswind cannot leave grid")
	nav.has_target = true
	nav.motion_wait = 2
	nav.hold_anchor = boundary
	nav.hold_anchor_valid = true
	var waiting: Array = nav.predict_path(boundary, [aim], 2, wind_tick)
	var hold_first: Vector3 = nav.hold_dynamics(boundary, boundary, wind_tick, Engine.time_scale / Engine.physics_ticks_per_second, Vector3.ZERO).position
	check(waiting[1].is_equal_approx(hold_first), "Response delay uses stationkeeping model")
	nav.cancel_current_target()
	check(not nav.has_target and nav.motion_wait == 0, "Cancellation clears pending motion")
	check(nav.hold_anchor == vehicle.global_position, "Cancellation anchors at actual position")
	# Check the actual physics entry point against prediction over idle, response
	# delay, moving, arrival and subsequent stationkeeping.
	vehicle.global_position = Vector3(1.5, 1.5, 1.5)
	nav.cancel_current_target()
	nav.flight_speed = 1.0
	nav.current_path.assign([Vector3(2.5, 1.5, 1.5)])
	nav.current_target_pos = nav.current_path[0]
	nav._edge_start = Vector3i(1, 1, 1)
	nav.has_target = true
	nav.motion_wait = 2
	var dt := Engine.time_scale / Engine.physics_ticks_per_second
	var predicted: Array = nav.predict_path(vehicle.global_position, nav.current_path, 1200, model.tick + 1)
	for step in range(1200):
		model.tick += 1
		nav._physics_process(dt)
		check(vehicle.global_position.is_equal_approx(predicted[step + 1]), "Physics and prediction agree through hold and arrival at %d: %s vs %s" % [step, vehicle.global_position, predicted[step + 1]])
	check(not nav.has_target, "Moving target completes")
	var held: Vector3 = vehicle.global_position
	var held_path: Array = nav.predict_hold_path(held, 60, model.tick + 1)
	for step in range(60):
		model.tick += 1
		nav._physics_process(dt)
		check(vehicle.global_position.is_equal_approx(held_path[step + 1]), "Idle prediction agrees with execution")
	check(vehicle.global_position.distance_to(nav.hold_anchor) < 0.1, "Stationkeeping remains bounded")
	# Drift into an occupied voxel or beyond the map is suppressed.
	var guarded_hold: Vector3 = nav.hold_dynamics(boundary, boundary, wind_tick, 1.0, Vector3.ZERO).position
	check(guarded_hold.z < 1.0, "Hold cannot enter a blocked neighboring cell")
	var guarded_outer: Vector3 = nav.hold_dynamics(outer, outer, wind_tick, 1.0, Vector3.ZERO).position
	check(guarded_outer.z < 4.0, "Hold cannot leave grid")
	nav.flight_speed = 100.0
	nav.grid_manager = null
	real_grid.free()
	# Rotor thrust and attitude constrain turns and braking.
	var saved_sources: Array = model.sources.duplicate()
	var saved_acceleration: float = model.vehicles[0].acceleration
	model.sources = ["motion"]
	model.vehicles[0].acceleration = 2.0
	nav.commit_rotor_state({"acceleration": Vector3.ZERO, "orientation": Quaternion.IDENTITY, "angular_velocity": Vector3.ZERO, "motors": PackedFloat32Array()})
	nav.flight_speed = 4.0
	var old_velocity := Vector3.RIGHT * 3.0
	var turn: Dictionary = nav.domain_motion_step(Vector3.ZERO, Vector3.UP * 5.0, 3.0, 0, dt, old_velocity)
	check(Vector3(turn.air_velocity).distance_to(old_velocity) <= 6.0 * dt + 0.00001, "Turn respects physical thrust bound")
	check(turn.position.x > 0.0, "Turn retains forward inertia")
	nav.motion_velocity = old_velocity
	nav.has_target = true
	nav.cancel_current_target()
	check(nav.motion_velocity == old_velocity, "Cancellation retains velocity for braking")
	var braking: Dictionary = nav.hold_dynamics(vehicle.global_position, nav.hold_anchor, 0, dt, nav.motion_velocity)
	check(Vector3(braking.air_velocity).distance_to(old_velocity) <= 6.0 * dt + 0.00001, "Hold braking respects physical thrust bound")
	check(braking.position != vehicle.global_position, "Cancellation does not teleport to a stop")
	nav.motion_velocity = Vector3.ZERO
	model.sources = saved_sources
	model.vehicles[0].acceleration = saved_acceleration
	controller.adjacent_safety = "estimated"
	var forecast_a: Array = nav.predict_path(vehicle.global_position, [vehicle.global_position + Vector3.RIGHT], 20, 10)
	var forecast_b: Array = nav.predict_path(vehicle.global_position, [vehicle.global_position + Vector3.RIGHT], 20, 510)
	check(forecast_a == forecast_b, "Estimated forecast cannot read future wind")
	controller.adjacent_safety = "legacy"
	nav.flight_speed = 100.0
	model.tick = 0
	model.advance([vehicle], grid)
	check(model.history[0][0].plan == [Vector3i(1, 0, 0)], "Plan snapshot captured")
	controller.published_plan[0] = Vector3i(2, 0, 0)
	check(model.history[0][0].plan == [Vector3i(1, 0, 0)], "Plan snapshot remains immutable")
	var fix: Vector3 = model.estimated_position(0, Vector3.ZERO)
	check(fix != Vector3.ZERO, "Localization perturbation")
	model.reset(42, 1, 3)
	model.record_discovery(0, Vector3i(1, 1, 1))
	for _step in range(40):
		model.advance([vehicle], grid)
	check(model.known.has(Vector3i(1, 1, 1)), "Map packet delivery")
	check(not model.frontiers.has(Vector3i(1, 1, 1)) and model.frontiers.size() == 6, "Frontier update")
	check(model.coverage_estimate(8) == 0.125, "Estimated coverage")
	var estimated_before: float = model.coverage_estimate_without_truth(Vector3i(2, 2, 2))
	check(estimated_before == 0.125, "Estimated coverage uses declared volume and observed occupancy")
	var delivered: Dictionary = model.peer_state(0, 0, Vector3.ONE, Vector3.ZERO).duplicate(true)
	check(delivered.has("pos"), "Peer packet")
	model.vehicles[0].link_loss = 1.0
	vehicle.position = Vector3(3, 0, 0)
	for _step in range(40):
		model.advance([vehicle], grid)
	var stale: Dictionary = model.peer_state(0, 0, vehicle.global_position, Vector3.ZERO)
	check(stale.pos == delivered.pos and stale.plan == delivered.plan, "Packet loss retains the last delivered snapshot")
	model.reset(42, 4, 3)
	check(model.delivered_peers.is_empty(), "Reset clears delivered peer snapshots")
	model.vehicles[0].false_free = 1.0
	var first_obstacle := Vector3i(3, 3, 3)
	model.record_occupied(0, first_obstacle)
	check(model.occupied_updates[0].has(first_obstacle), "First occupied observation is queued")
	model.accept_occupied_cell(first_obstacle, model.tick)
	model.occupied_updates.erase(0)
	model.record_occupied(0, first_obstacle)
	check(not model.occupied_updates.has(0), "Delivered static obstacle is not retransmitted")
	var false_free_cell := Vector3i(2, 1, 1)
	model.record_false_free(0, false_free_cell)
	check(model.outbox[0].has(false_free_cell), "False free return enters estimated map queue")
	model.packets.append({"session": model.episode_seed, "due": model.tick, "capture": model.tick, "cells": [false_free_cell]})
	model.deliver_maps(grid)
	check(model.known.has(false_free_cell), "False free return reaches estimated map")
	var base_tick: int = model.tick
	model.tick += 3
	model.record_occupied(0, false_free_cell)
	model.packets.append({"session": model.episode_seed, "due": model.tick, "capture": base_tick + 1, "cells": [], "occupied": [false_free_cell]})
	model.deliver_maps(grid)
	check(not model.known.has(false_free_cell), "Occupied return corrects false free estimate")
	model.packets.append({"session": model.episode_seed, "due": model.tick, "capture": base_tick, "cells": [false_free_cell]})
	model.deliver_maps(grid)
	check(not model.known.has(false_free_cell), "Late free packet cannot undo correction")
	model.packets.append({"session": model.episode_seed, "due": model.tick, "capture": base_tick + 2, "cells": [false_free_cell]})
	model.deliver_maps(grid)
	model.packets.append({"session": model.episode_seed, "due": model.tick, "capture": base_tick + 1, "cells": [], "occupied": [false_free_cell]})
	model.deliver_maps(grid)
	check(model.known.has(false_free_cell), "Older occupied packet cannot erase newer free observation")
	model.packets.append({"session": model.episode_seed, "due": model.tick, "capture": base_tick + 3, "cells": [], "occupied": [false_free_cell]})
	model.deliver_maps(grid)
	check(not model.known.has(false_free_cell), "Newer occupied packet supersedes free observation")
	var policy_grid := PolicyGrid.new()
	policy_grid.policy_model = model
	policy_grid.grid_size = Vector3i(4, 4, 4)
	policy_grid.cell_size = 1.0
	var origin := Vector3i(1, 1, 1)
	var destination := Vector3i(2, 1, 1)
	model.accept_free_cell(origin, model.tick + 5, policy_grid)
	check(not policy_grid.policy_trace_safe(origin, destination), "Unknown cells are not safe")
	model.accept_free_cell(destination, model.tick + 5, policy_grid)
	policy_grid.obstacle_cells[destination] = true
	check(policy_grid.policy_trace_safe(origin, destination), "Policy uses delivered map rather than hidden truth")
	check(policy_grid.trace_direct_cells(origin, destination).is_empty(), "Physical guard retains true obstacle")
	var diagonal := Vector3i(2, 2, 1)
	model.accept_free_cell(diagonal, model.tick + 5, policy_grid)
	check(not policy_grid.policy_trace_safe(origin, diagonal), "Unknown diagonal support blocks policy")
	model.accept_free_cell(Vector3i(1, 2, 1), model.tick + 5, policy_grid)
	check(policy_grid.policy_trace_safe(origin, diagonal), "Known diagonal support permits policy")
	var saved_map_sources: Array = model.sources.duplicate()
	model.sources = ["map", "sensing"]
	var immediate_free := Vector3i(3, 2, 1)
	model.record_discovery(0, immediate_free, policy_grid)
	check(model.known.has(immediate_free), "Discovery reaches map immediately without communications")
	model.record_occupied(0, immediate_free, policy_grid)
	check(model.estimated_occupied.has(immediate_free) and not model.known.has(immediate_free), "Occupied observation corrects immediate map")
	model.vehicles[0].false_free = 1.0
	model.tick += 1
	model.record_false_free(0, immediate_free, policy_grid)
	check(model.known.has(immediate_free) and not model.estimated_occupied.has(immediate_free), "False free observation reaches immediate map")
	model.sources = saved_map_sources
	var observer = preload("res://scripts/ai_controller_3d.gd").new()
	vehicle.domain_model = model
	observer.drone = vehicle
	observer.grid_manager = policy_grid
	var returns_before: Array = observer._estimated_obstacles()
	policy_grid.obstacle_cells[Vector3i(3, 0, 0)] = true
	check(observer._estimated_obstacles() == returns_before, "Hidden obstacle does not change policy returns")
	model.accept_occupied_cell(Vector3i(1, 0, 0), model.tick + 5)
	check(observer._estimated_obstacles().size() == returns_before.size() + 1, "Delivered occupied return enters policy observations")
	observer.free()
	policy_grid.free()
	model.vehicles[0].miss = 0.0
	model.vehicles[0].false_hit = 1.0
	var sensor_cell := Vector3i(2, 2, 2)
	check(not model.returns_cell(0, sensor_cell), "False occupied return")
	model.vehicles[0].false_hit = 0.0
	check(not model.returns_cell(0, sensor_cell), "False occupied return persists")
	model.tick += 30
	check(model.returns_cell(0, sensor_cell), "False occupied return expires")
	model.sources = ["communications"]
	model.reset(42, 3, 3)
	check(model.peer_state(0, 1, Vector3.ONE, Vector3.ZERO).pos == Vector3.ONE, "Communications-only bootstrap preserves exact position")
	var timed = preload("res://scripts/ai_controller_3d.gd").new()
	vehicle.domain_model = model
	timed.drone = vehicle
	timed.action_mode = "adjacent26"
	timed.adjacent_safety = "enforce"
	model.vehicles[0].link_loss = 0.0
	check(timed.queue_timed_command([0]), "Timed command queued")
	check(not timed.is_ready_for_decision() and timed.take_timed_command().is_empty(), "Command waits for delivery")
	model.tick += 10
	var timed_result: Dictionary = timed.take_timed_command()
	check(timed_result.expired and timed_result.action == [0], "Expired command retains original action")
	check(timed.timed_command_expirations == 1, "Expiry counted")
	check(timed.timed_command_ack_counts.expired == 1, "Expiry acknowledged")
	check(not timed.is_ready_for_decision(), "Expiry waits for return acknowledgment")
	model.tick += 5
	timed.deliver_timed_acknowledgments()
	check(timed.is_ready_for_decision(), "Delivered terminal acknowledgment releases decision")
	check(timed.queue_timed_command([1]), "Second command queued")
	model.tick = int(timed.pending_timed_command.due)
	check(not timed.take_timed_command().is_empty(), "Command received")
	timed.ack_timed_command("accepted")
	timed.ack_timed_command("started")
	timed.ack_timed_command("completed")
	check(timed.timed_command_ack_counts.received == 1 and timed.timed_command_ack_counts.accepted == 1 and timed.timed_command_ack_counts.started == 1 and timed.timed_command_ack_counts.completed == 1, "Acknowledgment stages counted")
	check(not timed.is_ready_for_decision(), "Completion waits for return acknowledgment")
	model.tick += 5
	timed.deliver_timed_acknowledgments()
	check(timed.is_ready_for_decision(), "Completion acknowledgment releases decision")
	check(timed.queue_timed_command([2]), "Third command queued")
	timed.cancel_pending_timed_command()
	check(timed.timed_command_ack_counts.cancelled == 1 and timed.take_timed_command().is_empty(), "Cancellation clears command")
	check(not timed.timed_ack_packets.is_empty(), "Acknowledgments are queued for return")
	model.tick += 5
	timed.deliver_timed_acknowledgments()
	model.tick += 10
	timed.deliver_timed_acknowledgments()
	check(timed.timed_ack_delivered > 0 and timed.timed_command_received_ack.status == "cancelled", "Latest returned acknowledgment delivered")
	var delivered_count: int = timed.timed_ack_delivered
	timed.timed_ack_packets.append({"session": model.episode_seed - 1, "due": 0, "sequence": 999, "status": "completed"})
	timed.deliver_timed_acknowledgments()
	check(timed.timed_ack_delivered == delivered_count and timed.timed_command_received_ack.status == "cancelled", "Previous episode acknowledgment rejected")
	timed.timed_ack_packets.append({"session": model.episode_seed, "due": 0, "sequence": 1001, "status": "completed"})
	timed.timed_ack_packets.append({"session": model.episode_seed, "due": 0, "sequence": 1000, "status": "received"})
	timed.deliver_timed_acknowledgments()
	check(timed.timed_command_received_ack.status == "completed", "Reordered older acknowledgment cannot replace newer status")
	model.vehicles[0].link_loss = 1.0
	check(timed.queue_timed_command([2]), "Command queued for return-link loss test")
	timed.ack_timed_command("received")
	check(timed.timed_ack_lost > 0, "Acknowledgment loss counted")
	timed.cancel_pending_timed_command()
	check(not timed.is_ready_for_decision(), "Lost terminal acknowledgment keeps decision blocked")
	model.tick += 10
	timed.deliver_timed_acknowledgments()
	check(timed.is_ready_for_decision() and timed.timed_ack_timeouts == 1, "Lost acknowledgment times out")
	check(timed.queue_timed_command([0]), "Queue before clock rollback")
	model.tick -= 1
	check(timed.take_timed_command().is_empty() and timed.pending_timed_command.is_empty(), "Clock rollback cancels future command")
	timed.free()
	# Severity zero selects the nominal model, and intermediate severity
	# scales the same seeded perturbations.
	model.severity = 0.0
	model.reset(42, 3, 3)
	check(not model.active, "Zero severity is nominal")
	model.severity = 0.5
	model.reset(42, 3, 3)
	check(model.active and Vector3(model.vehicles[0].bias).length() < 0.18 * 1.7321 * 0.5, "Intermediate severity scales bias")
	model.severity = 1.0
	model.sources = ["communications"]
	model.reset(42, 7, 3)
	model.vehicles[0].link_loss = 0.0
	model.vehicles[0].link_delay = 1
	# Avoid a simulated burst for this deterministic delivery check.
	model.tick = 10
	var assignment := Vector3(1, 2, 3)
	check(model.frontier_assignment(0, assignment) == Vector3.INF, "Assignment waits for delivery")
	model.tick = 12
	check(model.frontier_assignment(0, assignment) == assignment, "Assignment delivered")
	model.tick = 40
	model.vehicles[0].link_loss = 1.0
	check(model.frontier_assignment(0, assignment) == Vector3.INF, "Stale assignment expires during partition")
	model.sources = ["battery"]
	model.reset(42, 3, 3)
	check(model.active and model.speed_scale(0) == 1.0, "Motion disabled in battery ablation")
	check(model.sensor_radius(0, 3.0) == 3.0, "Sensing disabled in battery ablation")
	check(model.initial_charge(0) < 1.0, "Battery enabled in ablation")
	check(model.wind_at(Vector3.ZERO, 0) == Vector3.ZERO, "Wind disabled in battery ablation")
	model.clean_fraction = 1.0
	model.reset(42, 3, 3)
	check(model.enabled and not model.active, "Clean episode fraction")
	check(model.estimated_position(0, Vector3.ONE) == Vector3.ONE, "Clean episode localization")
	check(model.episode_record().active == false, "Clean episode record")
	model.clean_fraction = 0.0
	model.sources = ["battery"]
	model.empirical_profile = {"rows": [{"vehicles": [
		{"initial_charge": 0.4}, {"initial_charge": 0.6}, {"initial_charge": 0.8}
	]}]}
	model.reset(42, 9, 3)
	check(is_equal_approx(model.initial_charge(0), 0.4) and is_equal_approx(model.initial_charge(2), 0.8), "Empirical fleet rows apply per vehicle")
	check(model.episode_record().profile == "empirical", "Empirical profile identity")
	nav.free()
	vehicle.free()
	grid.free()
	if failures == 0:
		print("Passed domain randomization checks")
	quit(1 if failures else 0)

