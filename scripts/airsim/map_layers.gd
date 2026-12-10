extends Node3D

var occupied_count := 0
var free_count := 0
var revision := -1
var _occupied_mesh: MultiMesh
var _free_mesh: MultiMesh

func _ready() -> void:
	if DisplayServer.get_name() != "headless":
		_occupied_mesh = _make_layer("Occupied", Color(1.0, 0.53, 0.19), false)
		_free_mesh = _make_layer("Free", Color(0.13, 0.83, 0.78, 0.30), true)

func _make_layer(layer_name: String, color: Color, transparent: bool) -> MultiMesh:
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = color
	if transparent:
		material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	var box := BoxMesh.new()
	box.size = Vector3.ONE
	box.material = material
	var batch := MultiMesh.new()
	batch.transform_format = MultiMesh.TRANSFORM_3D
	batch.mesh = box
	var layer := MultiMeshInstance3D.new()
	layer.name = layer_name
	layer.multimesh = batch
	layer.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(layer)
	return batch

func set_free_visible(enabled: bool) -> void:
	var layer := get_node_or_null("Free") as MultiMeshInstance3D
	if layer:
		layer.visible = enabled

func apply_packet(packet: PackedByteArray, map_revision: int, count: int) -> void:
	if map_revision <= revision:
		return
	var occupied := PackedFloat32Array()
	var free := PackedFloat32Array()
	var filled := 0
	var empty := 0
	for index in range(count):
		var offset := 20 + index * 20
		var center := Vector3(packet.decode_float(offset + 4), -packet.decode_float(offset + 8), -packet.decode_float(offset))
		var size := packet.decode_float(offset + 12)
		var state := packet.decode_u32(offset + 16)
		if not center.is_finite() or not is_finite(size) or size <= 0.0 or state > 1:
			continue
		if state == 1:
			filled += 1
			if _occupied_mesh:
				_append_instance(occupied, center, size * 0.96)
		else:
			empty += 1
			if _free_mesh:
				_append_instance(free, center, size * 0.28)
	if _occupied_mesh:
		_occupied_mesh.instance_count = filled
		_occupied_mesh.buffer = occupied
		_free_mesh.instance_count = empty
		_free_mesh.buffer = free
	occupied_count = filled
	free_count = empty
	revision = map_revision

func _append_instance(buffer: PackedFloat32Array, center: Vector3, size: float) -> void:
	buffer.append_array(PackedFloat32Array([
		size, 0, 0, center.x,
		0, size, 0, center.y,
		0, 0, size, center.z,
	]))
