extends "res://scripts/ai_controller_3d.gd"

var fixture_decode_calls := 0

func _extract_action_values(action) -> Array[float]:
	fixture_decode_calls += 1
	return super._extract_action_values(action)
