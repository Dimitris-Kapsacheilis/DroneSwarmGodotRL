extends Node

const LOCAL_SCENE := "res://scenes/swarm_test.tscn"
const AIRSIM_SCENE := "res://scenes/airsim/octomap_viewer.tscn"
const SANDBOX_SCENE := "res://scenes/sandbox.tscn"

@export var use_airsim_bridge := false

func _ready() -> void:
	_launch.call_deferred()

func _launch() -> void:
	var bridge_enabled := use_airsim_bridge
	var sandbox_enabled := false
	var demo_enabled := false
	for option in OS.get_cmdline_args() + OS.get_cmdline_user_args():
		match option:
			"--airsim_bridge", "--airsim_bridge=true":
				bridge_enabled = true
			"--airsim_bridge=false":
				bridge_enabled = false

			"--sandbox":
				sandbox_enabled = true
			"--airsim_demo":
				demo_enabled = true

	var scene_path := SANDBOX_SCENE if sandbox_enabled else (AIRSIM_SCENE if demo_enabled else LOCAL_SCENE)
	if scene_path == LOCAL_SCENE and bridge_enabled:
		get_tree().set_meta("launch_airsim_bridge", true)
	var result := get_tree().change_scene_to_file(scene_path)
	if result != OK:
		push_error("Could not start %s (error %d)" % [scene_path, result])
		get_tree().quit(1)
