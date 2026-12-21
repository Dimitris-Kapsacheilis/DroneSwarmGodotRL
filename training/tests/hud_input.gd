extends SceneTree

func _initialize() -> void:
	_run.call_deferred()

func _click(control: Control) -> void:
	var point := control.get_global_transform_with_canvas() * (control.size * 0.5)
	var motion := InputEventMouseMotion.new()
	motion.position = point
	root.push_input(motion, true)
	for pressed in [true, false]:
		var event := InputEventMouseButton.new()
		event.position = point
		event.button_index = MOUSE_BUTTON_LEFT
		event.pressed = pressed
		root.push_input(event, true)

func _key(code: Key) -> void:
	for pressed in [true, false]:
		var event := InputEventKey.new()
		event.keycode = code
		event.pressed = pressed
		root.push_input(event, true)

func _run() -> void:
	var scene := preload("res://scenes/swarm_test.tscn").instantiate()
	root.add_child(scene)
	current_scene = scene
	var hud: Control = scene.get_node("CanvasLayer/HUD")
	for dimensions in [Vector2i(1280, 800), Vector2i(800, 500), Vector2i(1600, 900)]:
		root.size = dimensions
		await process_frame
		await process_frame
		var checkbox: CheckBox = hud.master_all_checkbox
		var before := checkbox.button_pressed
		_click(checkbox)
		if checkbox.button_pressed == before:
			push_error("Checkbox did not toggle with one click at %s" % dimensions)
			quit(1)
			return
		var option: OptionButton = hud.layout_option_button
		_click(option)
		await process_frame
		if not option.get_popup().visible:
			push_error("View menu did not open with one click at %s" % dimensions)
			quit(1)
			return
		option.get_popup().hide()
		await process_frame
		checkbox.grab_focus()
		before = checkbox.button_pressed
		_key(KEY_SPACE)
		if checkbox.button_pressed == before:
			push_error("Checkbox did not respond to Space at %s" % dimensions)
			quit(1)
			return
		var slider: HSlider = hud.speed_slider
		slider.grab_focus()
		var old_value := slider.value
		_key(KEY_LEFT)
		if slider.value >= old_value:
			push_error("Slider did not respond to Left at %s" % dimensions)
			quit(1)
			return
		option.grab_focus()
		await process_frame
		_key(KEY_ENTER)
		await process_frame
		if not option.get_popup().visible:
			push_error("View menu did not respond to Enter at %s" % dimensions)
			quit(1)
			return
		option.get_popup().hide()
	print("Passed HUD single-click input at three window sizes.")
	quit()
