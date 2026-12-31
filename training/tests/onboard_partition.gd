extends SceneTree

const Domain = preload("res://scripts/domain_randomization.gd")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var model = Domain.new()
	model.onboard_arbitration = true
	model.reset(1, 0, 3)
	var cell := Vector3i(2, 3, 4)
	model.record_discovery(0, cell)
	assert(model.local_free[0].has(cell))
	assert(not model.local_free.get(1, {}).has(cell))
	model.record_occupied(1, cell)
	assert(model.local_free[0].has(cell))
	assert(model.local_occupied[1].has(cell))
	model.history[0] = {1: {"pos": Vector3.ONE, "vel": Vector3.ZERO}}
	model.tick = 1
	assert(model.onboard_peer(0, 1).state.pos == Vector3.ONE)
	assert(model.onboard_peer(0, 2).is_empty())
	model.reset(1, 1, 3)
	assert(model.local_free.is_empty() and model.local_occupied.is_empty())
	assert(model.onboard_peer(0, 1).is_empty())
	model.enabled = true
	model.clean_fraction = 0.0
	model.reset(1, 2, 3)
	model.tick = 20
	model.vehicles[0].link_delay = 0
	model.vehicles[0].link_loss = 0.0
	model.initial_states[1] = {"pos": Vector3.ZERO, "vel": Vector3.ZERO}
	model.history[19] = {1: {"pos": Vector3.ONE, "vel": Vector3.ZERO, "fix_age": 2}}
	assert(model.onboard_peer(0, 1).age == 2)
	model.tick += 5
	model.peer_seen.clear()
	model.vehicles[0].link_loss = 1.0
	assert(model.onboard_peer(0, 1).is_empty())
	assert(model.diagnostics().p95_peer_age_ticks == 7)
	model.tick += 1
	model.peer_seen.clear()
	model.vehicles[0].link_loss = 0.0
	model.history[25] = {1: {"pos": Vector3.RIGHT, "vel": Vector3.ZERO}}
	assert(model.onboard_peer(0, 1).state.pos == Vector3.RIGHT)
	assert(model.diagnostics().peer_reconnections == 1)
	print("Passed onboard partition checks")
	quit()
