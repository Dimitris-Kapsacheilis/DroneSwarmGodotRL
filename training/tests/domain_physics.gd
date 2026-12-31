extends SceneTree

const Domain = preload("res://scripts/domain_randomization.gd")
var failures := 0

func check(condition: bool, message: String) -> void:
	if not condition:
		failures += 1
		push_error(message)

func _initialize() -> void:
	var model = Domain.new()
	model.enabled = true
	model.clean_fraction = 0.0
	model.reset(123, 4, 3)
	var p := Vector3(8, 2, 8)
	var wind: Vector3 = model.wind_at(p, 40)
	check(wind == model.wind_at(p, 40), "Shared wind replay")
	var speed := Engine.time_scale
	var rate := Engine.physics_ticks_per_second
	Engine.time_scale = speed * 4
	Engine.physics_ticks_per_second = rate * 4
	check(wind == model.wind_at(p, 40), "Acceleration of simulation must preserve gust phase")
	Engine.time_scale = speed
	Engine.physics_ticks_per_second = rate
	check(wind.distance_to(model.wind_at(p + Vector3.RIGHT * 0.001, 40)) < 0.001, "Spatial continuity")
	check(wind != model.wind_at(p + Vector3.RIGHT * 5, 40), "Spatial variation")
	check(wind != model.wind_at(p, 80), "Temporal variation")
	model.tick = 40
	var dir := -wind.normalized()
	check(model.energy_scale(0, true, false, p, dir) > model.energy_scale(0, true, false, p, -dir), "Headwind costs more")
	check(model.energy_scale(0, true, true, p, dir) > model.energy_scale(0, true, false, p, dir), "Climb costs more")
	var hover_cost: float = model.energy_scale(0, false, false, p)
	# Wind acts even with zero commanded flight speed.
	var nav = preload("res://scripts/navigator.gd").new()
	nav.domain_model = model
	nav.flight_speed = 0.0
	model.sources = ["wind"]
	var held: Dictionary = nav.hold_dynamics(p, p, 40, 0.1, Vector3.ZERO)
	check(Vector3(held.position).distance_to(p) > 0.000001, "Stationary vehicle drifts in wind")
	model.live_mode = true
	model.live_strength["wind"] = 10.0
	var physical_wind: Vector3 = model.wind_at(p, 40)
	check(physical_wind.length() >= 5.99 and physical_wind.length() <= 10.01, "Live wind is in m/s")
	check(is_equal_approx(nav.preview_wind_velocity(p, 40).length(), physical_wind.length() * nav.world_units_per_meter), "Wind world conversion")
	model.live_mode = false
	model.live_strength.clear()
	model.sources = ["battery"]
	nav.free()

	check(hover_cost > model.energy_scale(0, false, false, p), "Wind increases hover cost")
	model.sources = Domain.SOURCES.duplicate()
	var params: Dictionary = model.map_parameters()
	check(params.family in ["forest", "corridor", "irregular"], "Known map family")
	check(params.corridor_half_width > 0, "Positive passage width")
	model.reset(123, 4, 3)
	check(params == model.map_parameters(), "Map replay")
	check(wind == model.wind_at(p, 40), "Wind replay")
	if failures == 0:
		print("Passed domain physics checks")
	quit(1 if failures else 0)
