extends SceneTree

const Domain = preload("res://scripts/domain_randomization.gd")
const Vehicle = preload("res://scenes/drone.tscn")

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var grid := GridManager.new()
	grid.name = "GridManager"
	root.add_child(grid)
	var model = Domain.new()
	model.enabled = true
	model.clean_fraction = 0.0
	model.sources = ["battery"]
	model.reset(42, 0, 2)
	model.vehicles[0].initial_charge = 0.5
	model.vehicles[0].battery_bias = 0.03
	model.vehicles[1].initial_charge = 1.0
	model.vehicles[1].battery_bias = -0.02
	var weak = Vehicle.instantiate()
	var strong = Vehicle.instantiate()
	weak.drone_id = 0
	strong.drone_id = 1
	weak.domain_model = model
	strong.domain_model = model
	root.add_child(weak)
	root.add_child(strong)
	weak.reset_battery()
	strong.reset_battery()
	assert(is_equal_approx(weak.battery_diagnostics().true_charge, 0.5))
	assert(is_equal_approx(weak.battery_diagnostics().estimated_charge, 0.53))
	assert(weak.battery_diagnostics().estimated_lower_bound <= 0.5)
	model.vehicles[0].energy_scale = 2.0
	model.vehicles[0].payload_scale = 1.0
	model.vehicles[0].temperature_scale = 1.0
	weak._physics_process(3.0)
	assert(is_equal_approx(weak.energy_used, 6.0))
	assert(is_equal_approx(weak.current_battery, weak.max_battery * 0.5 - 6.0))
	assert(weak.minimum_charge < strong.minimum_charge)
	assert(is_equal_approx(weak.maximum_estimation_error, 0.03))
	weak._physics_process(1000.0)
	assert(is_zero_approx(weak.current_battery))
	assert(is_equal_approx(weak.energy_used, weak.max_battery * 0.5))
	grid.queue_free()
	weak.free()
	strong.free()
	print("Passed battery reserve checks")
	quit()
