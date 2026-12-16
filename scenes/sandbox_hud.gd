extends CanvasLayer

const WIDTH := 292
const MODES := ["trajectory", "local_step", "discrete", "bounded_routes"]
const MISSIONS := ["patrol", "coverage"]
const SHAPES := ["cone", "box", "legacy"]

@onready var world = get_parent()
var stack: VBoxContainer
var tabs: TabContainer
var status: Label
var stats: Label
var drone_picker: OptionButton
var motion_picker: OptionButton
var scans: CheckButton
var solo_sensor: CheckButton
var trainer: CheckButton
var airsim: CheckButton
var rl_port: SpinBox
var udp_port: SpinBox
var map_container: SubViewportContainer
var map_view: SubViewport
var locked_controls: Array[Control] = []
var was_connected := false
var connecting := false


func _ready() -> void:
	_build.call_deferred()


func _build() -> void:
	map_container = SubViewportContainer.new()
	map_container.stretch = true
	map_container.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(map_container)
	map_container.set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	map_container.offset_left = WIDTH
	map_container.hide()
	map_view = SubViewport.new()
	map_view.own_world_3d = true
	map_container.add_child(map_view)

	var panel := PanelContainer.new()
	add_child(panel)
	panel.set_anchors_and_offsets_preset(Control.PRESET_LEFT_WIDE)
	panel.offset_right = WIDTH
	var background := StyleBoxFlat.new()
	background.bg_color = Color("1b2025")
	background.border_color = Color("4e656a")
	background.border_width_right = 1
	for side in [SIDE_LEFT, SIDE_TOP, SIDE_RIGHT, SIDE_BOTTOM]:
		background.set_content_margin(side, 13)
	panel.add_theme_stylebox_override("panel", background)
	var column := VBoxContainer.new()
	column.add_theme_constant_override("separation", 8)
	panel.add_child(column)
	var title := Label.new()
	title.text = "Swarm Sandbox"
	title.add_theme_font_size_override("font_size", 22)
	column.add_child(title)
	status = Label.new()
	status.text = "Local simulation"
	status.modulate = Color("9ee3d5")
	status.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	column.add_child(status)
	stats = Label.new()
	stats.add_theme_font_size_override("font_size", 13)
	stats.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	column.add_child(stats)
	var switches := HBoxContainer.new()
	column.add_child(switches)
	trainer = _toggle("RL trainer", false, _on_trainer, false, switches)
	trainer.tooltip_text = "Connect to train_sb3.py listening on the RL TCP port."
	airsim = _toggle("AirSim", false, _on_airsim, false, switches)
	airsim.tooltip_text = "Open the read-only AirSim OctoMap receiver."
	tabs = TabContainer.new()
	tabs.size_flags_vertical = Control.SIZE_EXPAND_FILL
	tabs.add_theme_font_size_override("font_size", 13)
	column.add_child(tabs)

	_section("Flight")
	drone_picker = _choice("Inspect drone", [], 0, _select_drone, false)
	_refresh_drones()
	motion_picker = _choice("Movement", ["Idle", "Keyboard", "Random"], 0, _movement_changed)
	motion_picker.tooltip_text = "Keyboard: WASD to move, Space/E to climb, Ctrl/Q to descend."
	var flight_hint := Label.new()
	flight_hint.text = "WASD move  |  Space / E climb  |  Ctrl / Q descend"
	flight_hint.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	stack.add_child(flight_hint)
	_number("Speed (m/s)", 1, 100, 1, world.flight_speed, func(value):
		world.flight_speed = value
		world.apply_controller_settings()
	)
	_number("Heading (deg)", -180, 180, 5, 0, world.set_heading)
	_choice("Camera", ["Close", "Top", "Side", "Map"], 0, func(index): world.camera_mode = index, false)
	_number("Camera distance", 0.4, 3.0, 0.1, 1.0, func(value): world.zoom = value, false)

	_section("Sensor")
	_choice("Mission", ["Patrol", "Coverage"], 0, func(index): _change_sensor("mission", MISSIONS[index]))
	_choice("Footprint", ["Cone", "Box", "Sphere"], 0, func(index): _change_sensor("sensor_shape", SHAPES[index]))
	_number("Cone depth (voxels)", 1, 30, 1, world.grid.cone_length_voxels, func(value): _change_sensor("cone_length_voxels", int(value)))
	_number("Cone FOV (deg)", 10, 170, 5, world.grid.cone_fov_degrees, func(value): _change_sensor("cone_fov_degrees", value))
	_number("Box/sphere radius", 1, 12, 0.5, world.grid.sensor_radius, func(value): _change_sensor("sensor_radius", value))
	_number("Heat lifetime (s)", 5, 600, 5, world.grid.heat_decay_seconds, func(value): _change_sensor("heat_decay_seconds", value))
	_number("Distance falloff", 0, 4, 0.1, world.grid.heat_distance_falloff, func(value): _change_sensor("heat_distance_falloff", value))
	scans = _toggle("Live scanning", true, func(enabled): world.grid.sensor_sampling_enabled = enabled)
	solo_sensor = _toggle("Scan selected drone only", false, _set_solo_sensor)
	var sensor_buttons := HBoxContainer.new()
	stack.add_child(sensor_buttons)
	_button(sensor_buttons, "Scan once", func(): world.grid.sample_sensor_footprints())
	_button(sensor_buttons, "Clear trail", func(): world.grid.clear_sensor_history())

	_section("Scene")
	_number("Drones", 1, 8, 1, 1, func(value):
		world.swarm.num_drones = int(value)
		world.rebuild_layout()
		_refresh_drones()
	)
	_number("Obstacles", 0, 8, 1, 0, func(value):
		world.get_node("Obstacles").spawn_count = int(value)
		world.rebuild_layout()
	)
	_number("No-fly zones", 0, 4, 1, 0, func(value):
		world.get_node("NoFlyZoneManager").num_zones = int(value)
		world.rebuild_layout()
	)
	_number("Layout seed", 1, 99999, 1, world.layout_seed, func(value):
		world.layout_seed = int(value)
		world.rebuild_layout()
	)
	_button(stack, "Reset layout", world.rebuild_layout)

	_section("RL")
	_choice("RL actions", ["Trajectory", "Local step", "Discrete", "Bounded routes"], 3, func(index):
		world.rl_action_mode = MODES[index]
		world.apply_controller_settings()
	)
	_number("RL action repeat", 1, 30, 1, world.sync_node.action_repeat, func(value):
		world.sync_node.action_repeat = int(value)
		world.apply_controller_settings()
	)
	rl_port = _number("RL TCP port", 1024, 65535, 1, 11008, func(_value): pass)
	udp_port = _number("AirSim UDP port", 1024, 65535, 1, 5005, func(_value): pass)
	tabs.current_tab = 1


func _section(caption: String) -> void:
	var scroll := ScrollContainer.new()
	scroll.name = caption
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	tabs.add_child(scroll)
	stack = VBoxContainer.new()
	stack.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	stack.add_theme_constant_override("separation", 6)
	scroll.add_child(stack)


func _row(caption: String, control: Control, locks: bool) -> void:
	var row := HBoxContainer.new()
	var label := Label.new()
	label.text = caption
	label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	label.add_theme_font_size_override("font_size", 13)
	row.add_child(label)
	control.custom_minimum_size.x = 100
	row.add_child(control)
	stack.add_child(row)
	if locks:
		locked_controls.append(control)


func _number(caption: String, low: float, high: float, step: float, value: float, changed: Callable, locks := true) -> SpinBox:
	var number := SpinBox.new()
	number.min_value = low
	number.max_value = high
	number.step = step
	number.value = value
	number.value_changed.connect(changed)
	_row(caption, number, locks)
	return number


func _choice(caption: String, items: Array, index: int, changed: Callable, locks := true) -> OptionButton:
	var choice := OptionButton.new()
	choice.fit_to_longest_item = false
	choice.focus_mode = Control.FOCUS_NONE
	for item in items:
		choice.add_item(str(item))
	if not items.is_empty():
		choice.select(index)
	choice.item_selected.connect(changed)
	_row(caption, choice, locks)
	return choice


func _toggle(caption: String, enabled: bool, changed: Callable, locks := true, parent: Control = null) -> CheckButton:
	var toggle := CheckButton.new()
	toggle.text = caption
	toggle.focus_mode = Control.FOCUS_NONE
	toggle.button_pressed = enabled
	toggle.toggled.connect(changed)
	(parent if parent != null else stack).add_child(toggle)
	if locks:
		locked_controls.append(toggle)
	return toggle


func _button(parent: Control, caption: String, action: Callable) -> void:
	var button := Button.new()
	button.text = caption
	button.focus_mode = Control.FOCUS_NONE
	button.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	button.pressed.connect(action)
	parent.add_child(button)
	locked_controls.append(button)


func _refresh_drones() -> void:
	drone_picker.clear()
	for drone in world.swarm.drones:
		drone_picker.add_item(drone.name)
	world.selected_drone = mini(world.selected_drone, drone_picker.item_count - 1)
	drone_picker.select(world.selected_drone)
	if is_instance_valid(solo_sensor) and solo_sensor.button_pressed:
		world.grid.sensor_drone_filter = world.selected_drone


func _select_drone(index: int) -> void:
	world.selected_drone = index
	if solo_sensor.button_pressed and not world.sync_node.connected:
		_set_solo_sensor(true)


func _set_solo_sensor(enabled: bool) -> void:
	world.grid.sensor_drone_filter = world.selected_drone if enabled else -1
	world.grid.clear_sensor_history()


func _movement_changed(index: int) -> void:
	world.cancel_flight()
	world.movement = index
	var focus := get_viewport().gui_get_focus_owner()
	if focus:
		focus.release_focus()


func _change_sensor(key: String, value: Variant) -> void:
	world.grid.set(key, value)
	world.grid.clear_sensor_history()
	if world.grid.sensor_sampling_enabled:
		world.grid.sample_sensor_footprints()


func _on_trainer(enabled: bool) -> void:
	if not enabled:
		if world.sync_node.connected:
			world.sync_node._close_training()
		world.cancel_flight()
		return
	connecting = true
	status.text = "Connecting to RL trainer..."
	_connect_trainer.call_deferred()


func _connect_trainer() -> void:
	await get_tree().process_frame
	was_connected = world.connect_trainer(int(rl_port.value))
	connecting = false
	trainer.set_pressed_no_signal(was_connected)
	motion_picker.select(0)
	scans.set_pressed_no_signal(world.grid.sensor_sampling_enabled)
	solo_sensor.set_pressed_no_signal(world.grid.sensor_drone_filter >= 0)
	status.text = "RL trainer connected" if was_connected else "No RL trainer on port %d" % int(rl_port.value)


func _on_airsim(enabled: bool) -> void:
	if enabled:
		var opened: bool = world.open_airsim_view(int(udp_port.value), map_view)
		map_container.visible = opened
		airsim.set_pressed_no_signal(opened)
		if not opened:
			status.text = "AirSim UDP port %d unavailable" % int(udp_port.value)
	else:
		world.close_airsim_view(map_view)
		map_container.hide()
		status.text = "Local simulation"


func _process(_delta: float) -> void:
	if not is_instance_valid(stats) or not is_instance_valid(airsim):
		return
	var connected: bool = world.sync_node.connected
	var in_airsim: bool = world.map_receiver != null
	if was_connected and not connected:
		trainer.set_pressed_no_signal(false)
		world.cancel_flight()
		status.text = "RL disconnected"
		was_connected = false
	var locked := connected or in_airsim or connecting
	for control in locked_controls:
		if control is SpinBox:
			control.editable = not locked
		elif control is BaseButton:
			control.disabled = locked
	trainer.disabled = in_airsim or connecting
	airsim.disabled = connected or connecting
	if in_airsim:
		var ready_map: bool = world.map_receiver.has_complete_map
		status.text = "AirSim map received" if ready_map else "Waiting for AirSim map (UDP %d)" % int(udp_port.value)
		stats.text = "Read-only map view"
	else:
		var drone: Node3D = world.get_selected_drone()
		var position_text := ""
		if drone:
			var position := drone.global_position
			position_text = "%s  (%.1f, %.1f, %.1f)" % [drone.name, position.x, position.y, position.z]
		var score: String = "Coverage %.2f%%" % world.grid.get_coverage_percentage()
		if world.grid.is_patrol():
			score = "Heat %.2f%% | Warm %.2f%%\n%.1f / %d free voxels" % [
				world.grid.patrol_heat.heat_percent, world.grid.get_warm_voxel_percentage(),
				world.grid.patrol_heat.total_heat, world.grid.total_traversable_cells,
			]
		stats.text = "%s\n%s" % [position_text, score]
		if world.swarm.swarm_failed and not connected:
			stats.text += "\n" + world.swarm.last_failure_reason
