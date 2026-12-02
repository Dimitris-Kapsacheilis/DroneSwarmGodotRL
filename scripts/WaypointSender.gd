extends Node
class_name WaypointSender

signal position_received(position: Vector3)

@export var receiver_ip: String = "127.0.0.1"
@export var receiver_port: int = 5006

var udp := PacketPeerUDP.new()
var seconds_until_hello := 0.0
var controller_ready := false


func _ready() -> void:
	var error := udp.connect_to_host(receiver_ip, receiver_port)
	if error != OK:
		push_error("[WaypointSender] Could not configure UDP: %s" % error)
		set_process(false)


func _process(delta: float) -> void:
	seconds_until_hello -= delta
	if seconds_until_hello <= 0.0:
		seconds_until_hello = 1.0
		_send({"type": "hello", "frame_id": "map"})

	while udp.get_available_packet_count() > 0:
		var data = JSON.parse_string(udp.get_packet().get_string_from_utf8())
		if not data is Dictionary or data.get("type") != "position" or data.get("frame_id") != "map":
			continue
		controller_ready = data.get("controller_ready", false) == true
		var position := Vector3(float(data["y"]), -float(data["z"]), -float(data["x"]))
		if position.is_finite():
			position_received.emit(position)


func send_waypoint(position: Vector3) -> bool:
	# Godot (east, up, south) to the obstacle detector's map (north, east, down).
	return _send({
		"type": "waypoint",
		"x": -position.z,
		"y": position.x,
		"z": -position.y,
		"frame_id": "map"
	})


func _send(data: Dictionary) -> bool:
	return udp.is_socket_connected() and udp.put_packet(JSON.stringify(data).to_utf8_buffer()) == OK
