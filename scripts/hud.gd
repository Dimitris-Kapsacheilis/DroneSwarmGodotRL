# hud.gd
extends Control

@onready var coverage_text: Label = $MissionStats/Coverage
@onready var heat_text: Label = $MissionStats/Heat
@onready var heat_score_text: Label = $MissionStats/HeatScore
@onready var camera_mode_text: Label = get_node_or_null("CameraMode")
@onready var grid_manager = get_node_or_null("/root/Swarm Test/GridManager")

# --- UI Slider Nodes ---
@onready var speed_slider: HSlider = get_node_or_null("DroneSpeed/SpeedSlider")
@onready var speed_label: Label = get_node_or_null("DroneSpeed/SpeedLabel")

# --- Container for dynamic checkboxes ---
@onready var trail_toggles_container: VBoxContainer = get_node_or_null("TrailToggles")

# --- Multi-Screen Viewport Management ---
# Searches for MultiViewContainer either as a sibling or under root
@onready var multi_view_container: GridContainer = get_node_or_null("/root/Swarm Test/MultiViewContainer")
@onready var layout_option_button: OptionButton = get_node_or_null("ViewLayoutOption")

var view_containers: Array[SubViewportContainer] = []
var master_all_checkbox: CheckBox = null
var unvisited_option: OptionButton
var fog_toggle: CheckBox
var step_stats: Label
var created_drone_checkboxes: Dictionary = {}
var _is_updating_toggles: bool = false

var fast_speed_toggle: CheckButton
var realistic_speed := 10.0
var fast_speed := 100.0

var domain_panel: VBoxContainer
var domain_button: Button
var live_enabled: CheckButton
var saved_domain_settings: Dictionary = {}
var live_status: Label
var live_checks: Dictionary = {}
var live_sliders: Dictionary = {}

func _domain_world():
	return grid_manager.get_parent() if is_instance_valid(grid_manager) else null

func _setup_domain_controls() -> void:
	var world = _domain_world()
	if world == null or not world.has_method("get_domain_model"):
		return
	var box := VBoxContainer.new()
	add_child(box)
	box.anchor_left = 1.0
	box.anchor_right = 1.0
	box.offset_left = -280
	box.offset_right = -12
	box.offset_top = 12
	domain_button = Button.new()
	domain_button.text = "Domain randomization ▾"
	box.add_child(domain_button)
	var scroll := ScrollContainer.new()
	scroll.custom_minimum_size = Vector2(260, 360)
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	box.add_child(scroll)
	scroll.hide()
	domain_button.pressed.connect(func(): scroll.visible = not scroll.visible)
	domain_panel = VBoxContainer.new()
	domain_panel.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	scroll.add_child(domain_panel)
	live_enabled = CheckButton.new()
	live_enabled.text = "Enable live overrides"
	domain_panel.add_child(live_enabled)
	live_enabled.toggled.connect(_toggle_live_domain)
	var model = world.get_domain_model()
	for source: String in ["localization", "sensing", "communications", "motion", "wind", "map", "battery"]:
		var check := CheckButton.new()
		check.text = source.capitalize()
		domain_panel.add_child(check)
		live_checks[source] = check
		check.toggled.connect(_set_live_source.bind(source))
		var label := Label.new()
		domain_panel.add_child(label)
		var slider := HSlider.new()
		slider.min_value = 0
		slider.max_value = 30.0 if source == "wind" else 1.5
		slider.step = 0.05
		slider.value = 5.0 if source == "wind" else 1.0
		label.text = "Wind 5.00 m/s" if source == "wind" else "Strength 1.00"
		domain_panel.add_child(slider)
		live_sliders[source] = slider
		slider.value_changed.connect(_set_live_strength.bind(source, label))
	var restart := Button.new()
	restart.text = "Restart to apply map changes"
	domain_panel.add_child(restart)
	restart.pressed.connect(_restart_live_domain)
	var wind_visual_toggle := CheckButton.new()
	wind_visual_toggle.text = "Show wind particles"
	wind_visual_toggle.button_pressed = true
	domain_panel.add_child(wind_visual_toggle)
	wind_visual_toggle.toggled.connect(func(visible: bool):
		var visuals = _domain_world().get_node_or_null("WindVisuals") if _domain_world() else null
		if visuals:
			visuals.visible = visible
	)
	live_status = Label.new()
	live_status.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	domain_panel.add_child(live_status)
	live_status.text = "Enable overrides to experiment. Enabling restarts the episode."
	for source: String in live_checks:
		live_checks[source].set_pressed_no_signal(model.enabled and model.sources.has(source))
		_set_live_controls(false)

func _set_live_controls(enabled: bool) -> void:
	for source in live_checks:
		live_checks[source].disabled = not enabled
		live_sliders[source].editable = enabled

func _toggle_live_domain(enabled: bool) -> void:
	var world = _domain_world()
	if world == null:
		return
	var model = world.get_domain_model()
	if enabled:
		saved_domain_settings = {"enabled": model.enabled, "severity": model.severity, "clean_fraction": model.clean_fraction, "sources": model.sources.duplicate()}
		model.live_mode = true
		model.enabled = true
		model.severity = 1.0
		model.clean_fraction = 0.0
		model.sources.clear()
		for source: String in live_checks:
			if live_checks[source].button_pressed:
				model.sources.append(source)
			model.live_strength[source] = live_sliders[source].value
	else:
		model.live_mode = false
		if not saved_domain_settings.is_empty():
			model.enabled = saved_domain_settings.enabled
			model.severity = saved_domain_settings.severity
			model.clean_fraction = saved_domain_settings.clean_fraction
			model.sources = saved_domain_settings.sources.duplicate()
		model.live_strength.clear()
	_set_live_controls(enabled)
	_restart_live_domain()

func _set_live_source(enabled: bool, source: String) -> void:
	var model = _domain_world().get_domain_model()
	if enabled and not model.sources.has(source):
		model.sources.append(source)
	elif not enabled:
		model.sources.erase(source)
	if source == "map":
		live_status.text = "Restart to apply map changes."

func _set_live_strength(value: float, source: String, label: Label) -> void:
	label.text = ("Wind %.2f m/s" % value) if source == "wind" else ("Strength %.2f" % value)
	var model = _domain_world().get_domain_model()
	if not model.live_mode:
		return
	model.live_strength[source] = value
	model.apply_live_parameters()
	if source == "map":
		live_status.text = "Restart to apply map changes."

func _restart_live_domain() -> void:
	var world = _domain_world()
	if world != null:
		world.get_node("Swarm Controller").reset_environment()
		live_status.text = "Episode restarted."

func _ready() -> void:
	process_mode = Node.PROCESS_MODE_ALWAYS
	_setup_domain_controls.call_deferred()
	step_stats = Label.new()
	step_stats.add_theme_constant_override("outline_size", 4)
	step_stats.text = "Physics ticks 0\nDecisions (team) 0"
	$MissionStats.add_child(step_stats)
	for control in [$MissionStats, $DroneSpeed, $TrailToggles, $ViewLayoutOption]:
		control.set_meta("hud_origin", control.position)
	get_viewport().size_changed.connect(_fit_controls)
	_fit_controls()
	# Fallback search for MultiViewContainer if path differs
	if multi_view_container == null:
		multi_view_container = get_tree().root.find_child("MultiViewContainer", true, false)

	# 1. Setup Speed Slider
	if speed_slider != null:
		fast_speed_toggle = CheckButton.new()
		fast_speed_toggle.text = "High speed (simulation)"
		speed_slider.get_parent().add_child(fast_speed_toggle)
		fast_speed_toggle.toggled.connect(_toggle_high_speed)
		speed_slider.value_changed.connect(_on_speed_slider_changed)
		_sync_speed_display.call_deferred()


	# 2. Setup Checkboxes
	_setup_trail_toggle_ui()

	# 3. Setup Multi-Screen Dropdown (Default: Top-Down view)
	_setup_layout_dropdown()

func _fit_controls() -> void:
	# Keep controls inside short windows while preserving their logical hit areas.
	var height := get_viewport().get_visible_rect().size.y
	var factor := clampf(height / 560.0, 0.65, 1.0)
	for control in [$MissionStats, $DroneSpeed, $TrailToggles, $ViewLayoutOption]:
		control.scale = Vector2.ONE * factor
		control.position = control.get_meta("hud_origin") * factor

func _process(_delta: float) -> void:
	if grid_manager != null:
		var sync_node = grid_manager.get_parent().get_node_or_null("Sync")
		var decisions := 0
		for drone in get_tree().get_nodes_in_group("drones"):
			var controller = drone.get_node_or_null("AIController3D")
			if controller != null:
				decisions += int(controller._policy_decisions)
		if sync_node != null and step_stats != null:
			var world = grid_manager.get_parent()
			step_stats.text = "Physics ticks %d\nDecisions (team) %d" % [world.simulation_physics_ticks, decisions]
		var patrol: bool = grid_manager.is_patrol()
		coverage_text.visible = true
		heat_text.visible = patrol
		heat_score_text.visible = patrol
		if patrol:
			coverage_text.text = "Warm voxels %.2f%%" % grid_manager.get_warm_voxel_percentage()
			heat_text.text = "Patrol heat %.2f%%" % grid_manager.patrol_heat.heat_percent
			heat_score_text.text = "Heat %.1f / %d free\nRevisited %.2f%% (%.0fs gap)" % [
				grid_manager.patrol_heat.total_heat, grid_manager.total_traversable_cells,
				grid_manager.patrol_heat.revisited_percent(grid_manager.total_traversable_cells), grid_manager.patrol_heat.revisit_seconds]
		elif grid_manager.is_route_mission() and grid_manager.route_mission:
			var metrics: Dictionary = grid_manager.route_mission.metrics(get_tree().get_nodes_in_group("drones").size())
			coverage_text.text = ("Contact %.1f%%" % (100.0 * metrics.contact_fraction)) if grid_manager.mission == "following" else ("Slot RMS %.2f" % metrics.formation_rms)
		else:
			coverage_text.text = "Coverage %.2f%%" % grid_manager.get_coverage_percentage()

	# Dynamically register drone checkboxes as drones spawn
	if unvisited_option and grid_manager:
		unvisited_option.visible = grid_manager.mission == "coverage"
	if fog_toggle and grid_manager:
		fog_toggle.visible = grid_manager.mission == "coverage"
	_sync_drone_checkboxes()

# =====================================================
# MULTI-SCREEN VIEWPORT LAYOUTS
# =====================================================

func _setup_layout_dropdown() -> void:
	view_containers.clear()
	if multi_view_container != null:
		for child in multi_view_container.get_children():
			if child is SubViewportContainer:
				view_containers.append(child)

	if layout_option_button != null:
		layout_option_button.clear()
		layout_option_button.add_item("1 Screen (Top-Down View)", 0)
		layout_option_button.add_item("1 Screen (Follow View)", 1)
		layout_option_button.add_item("1 Screen (Manual View)", 2)
		layout_option_button.add_item("1 Screen (Side View)", 3)
		layout_option_button.add_item("2 Screens (Top-Down + Follow)", 4)
		layout_option_button.add_item("2 Screens (Top-Down + Side)", 5)
		layout_option_button.add_item("4 Screens (All Views)", 6)
		
		layout_option_button.item_selected.connect(_on_layout_selected)
		
		# Show all four camera views by default.
		layout_option_button.selected = 6
		_on_layout_selected(6)

func _on_layout_selected(index: int) -> void:
	if multi_view_container == null or view_containers.size() < 4:
		return

	# Hide all views first
	for container in view_containers:
		container.visible = false

	# View mapping based on scene order:
	# view_containers[0] = Follow
	# view_containers[1] = Manual
	# view_containers[2] = Top-Down / Static
	# view_containers[3] = Side
	match index:
		0: # 1 Screen (Top-Down View)
			multi_view_container.columns = 1
			view_containers[2].visible = true
		1: # 1 Screen (Follow View)
			multi_view_container.columns = 1
			view_containers[0].visible = true
		2: # 1 Screen (Manual View)
			multi_view_container.columns = 1
			view_containers[1].visible = true
		3: # 1 Screen (Side View)
			multi_view_container.columns = 1
			view_containers[3].visible = true
		4: # 2 Screens (Top-Down + Follow)
			multi_view_container.columns = 2
			view_containers[2].visible = true
			view_containers[0].visible = true
		5: # 2 Screens (Top-Down + Side)
			multi_view_container.columns = 2
			view_containers[2].visible = true
			view_containers[3].visible = true
		6: # 4 Screens (All 4)
			multi_view_container.columns = 2
			view_containers[0].visible = true
			view_containers[1].visible = true
			view_containers[2].visible = true
			view_containers[3].visible = true

	if camera_mode_text != null and layout_option_button != null:
		camera_mode_text.text = "View: " + layout_option_button.get_item_text(index)

# =====================================================
# SPEED SLIDER LOGIC
# =====================================================

# Read the scene configuration without changing checkpoint dynamics on startup.
func _sync_speed_display() -> void:
	var value := 100.0
	for drone in get_tree().get_nodes_in_group("drones"):
		var nav = drone.get_node_or_null("Navigator")
		if nav != null:
			var scale_factor := float(nav.world_units_per_meter)
			value = float(nav.flight_speed) / maxf(scale_factor, 0.001)
			break
	var high_speed := value > 100.0
	fast_speed_toggle.set_pressed_no_signal(high_speed)
	speed_slider.set_block_signals(true)
	speed_slider.min_value = 0.0
	speed_slider.max_value = maxf(1000.0, value) if high_speed else 100.0
	speed_slider.step = 0.5
	speed_slider.value = value
	speed_slider.set_block_signals(false)
	if high_speed:
		fast_speed = value
	else:
		realistic_speed = value
	speed_label.text = ("Simulation speed: %.1f m/s" if high_speed else "Drone airspeed: %.1f m/s") % value

func _toggle_high_speed(enabled: bool) -> void:
	speed_slider.set_block_signals(true)
	speed_slider.max_value = 1000.0 if enabled else 100.0
	speed_slider.value = fast_speed if enabled else realistic_speed
	speed_slider.set_block_signals(false)
	_on_speed_slider_changed(speed_slider.value)

func _on_speed_slider_changed(value: float) -> void:
	var high_speed := fast_speed_toggle != null and fast_speed_toggle.button_pressed
	if high_speed:
		fast_speed = value
	else:
		realistic_speed = value
	if speed_label != null:
		speed_label.text = ("Simulation speed: %.1f m/s" if high_speed else "Drone airspeed: %.1f m/s") % value
	_update_drone_speeds(value)

func _update_drone_speeds(new_speed: float) -> void:
	for drone in get_tree().get_nodes_in_group("drones"):
		if "flight_speed" in drone:
			drone.flight_speed = new_speed
		for child in drone.get_children():
			if "flight_speed" in child:
				var scale_factor := float(child.get("world_units_per_meter")) if "world_units_per_meter" in child else 1.0
				child.flight_speed = new_speed * scale_factor

# =====================================================
# DYNAMIC TRAIL CHECKBOX UI
# =====================================================

func _setup_trail_toggle_ui() -> void:
	if trail_toggles_container == null:
		return

	for child in trail_toggles_container.get_children():
		child.queue_free()

	unvisited_option = OptionButton.new()
	unvisited_option.add_item("Unvisited: Auto 80%", 0)
	unvisited_option.add_item("Unvisited: Always", 1)
	unvisited_option.add_item("Unvisited: Off", 2)
	if grid_manager:
		unvisited_option.select(grid_manager.unvisited_display_mode)
	unvisited_option.item_selected.connect(func(index: int):
		if grid_manager:
			grid_manager.unvisited_display_mode = index
	)
	trail_toggles_container.add_child(unvisited_option)
	fog_toggle = CheckBox.new()
	fog_toggle.text = "Fog of war"
	fog_toggle.visible = false
	if grid_manager:
		fog_toggle.button_pressed = grid_manager.coverage_fog_of_war
		fog_toggle.toggled.connect(grid_manager.set_coverage_fog_enabled)
	trail_toggles_container.add_child(fog_toggle)

	master_all_checkbox = CheckBox.new()
	master_all_checkbox.custom_minimum_size.y = 36
	master_all_checkbox.text = "All Trails"
	master_all_checkbox.button_pressed = true
	master_all_checkbox.toggled.connect(_on_all_trails_toggled)
	trail_toggles_container.add_child(master_all_checkbox)

func _sync_drone_checkboxes() -> void:
	if trail_toggles_container == null or grid_manager == null:
		return
	var patrol: bool = grid_manager.is_patrol()
	if grid_manager.is_route_mission():
		return
	if master_all_checkbox:
		master_all_checkbox.text = "Heat Map" if patrol else "All Trails"
	if patrol:
		return

	var drones = get_tree().get_nodes_in_group("drones")
	for drone in drones:
		if not is_instance_valid(drone):
			continue

		var d_id: int = drone.drone_id if "drone_id" in drone else drone.get_instance_id()
		
		if not created_drone_checkboxes.has(d_id):
			var d_color: Color = drone.drone_color if "drone_color" in drone else Color.WHITE
			var cb = CheckBox.new()
			cb.custom_minimum_size.y = 36
			var name_label = "Drone %d Trail" % (drone.drone_id + 1 if drone.drone_id >= 0 else d_id)
			cb.text = name_label
			cb.button_pressed = master_all_checkbox.button_pressed if master_all_checkbox else true
			
			cb.add_theme_color_override("font_color", d_color)
			cb.add_theme_color_override("font_pressed_color", d_color)
			cb.add_theme_color_override("font_hover_color", d_color.lightened(0.2))

			cb.toggled.connect(func(toggled_on: bool):
				_on_single_drone_toggled(d_id, toggled_on)
			)

			trail_toggles_container.add_child(cb)
			created_drone_checkboxes[d_id] = cb

func _on_single_drone_toggled(d_id: int, toggled_on: bool) -> void:
	if grid_manager != null:
		grid_manager.set_drone_trail_visible(d_id, toggled_on)

	if _is_updating_toggles:
		return

	_is_updating_toggles = true
	var all_checked = true
	for id in created_drone_checkboxes:
		var cb: CheckBox = created_drone_checkboxes[id]
		if is_instance_valid(cb) and not cb.button_pressed:
			all_checked = false
			break

	if master_all_checkbox != null:
		master_all_checkbox.button_pressed = all_checked
	_is_updating_toggles = false

func _on_all_trails_toggled(toggled_on: bool) -> void:
	if _is_updating_toggles:
		return

	if grid_manager != null:
		grid_manager.set_all_trails_visible(toggled_on)

	_is_updating_toggles = true
	for d_id in created_drone_checkboxes:
		var cb: CheckBox = created_drone_checkboxes[d_id]
		if is_instance_valid(cb):
			cb.button_pressed = toggled_on
	_is_updating_toggles = false
