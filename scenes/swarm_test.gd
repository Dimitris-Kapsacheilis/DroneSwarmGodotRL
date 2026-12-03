extends Node3D

func _ready() -> void:
	if DisplayServer.get_name() == "headless":
		for mesh_node in find_children("*", "MeshInstance3D", true, false):
			mesh_node.mesh = null
	$"Swarm Controller".reset_environment()

func set_training_seed(value: int) -> void:
	$"Swarm Controller".rng.seed = value
	$Obstacles.rng.seed = value + 1
