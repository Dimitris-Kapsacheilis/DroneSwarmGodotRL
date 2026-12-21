extends Node3D

const MapLayers = preload("res://scripts/airsim/map_layers.gd")
const DEFAULT_URL := "ws://127.0.0.1:9080"
const STATE_SECONDS := 0.1
const RETRY_SECONDS := 2.0
const ACK_TIMEOUT_MS := 30000
const MAX_MAP_ROWS := 50000
const MAX_MAP_STREAMS := 256

var endpoint := DEFAULT_URL
var roster_source: Callable
var context_source: Callable
var _trace_context_supported := false
var status := "Connecting"
var connected_drones := 0
var acknowledged_frames := 0
var acknowledged_waypoints := 0
var maps: Dictionary = {}
var free_visible := true
var arena_fingerprint := ""
var _peer: WebSocketPeer
var _retry_at := 0
var _next_frame_at := 0
var _pending_at := 0
var _pending_type := ""
var _seq := 0
var _known_ids: Array = []


static func launch_options() -> Dictionary:
	var result := {}
	for flag in OS.get_cmdline_args() + OS.get_cmdline_user_args():
		if flag in ["--airsim_bridge", "--airsim_bridge=true", "--airsim_bridge=false"]:
			result["enabled"] = flag != "--airsim_bridge=false"
		elif flag.begins_with("--airsim_url="):
			result["url"] = flag.trim_prefix("--airsim_url=")
		elif flag.begins_with("--airsim_drones="):
			result["drones"] = clampi(flag.trim_prefix("--airsim_drones=").to_int(), 1, 256)
		elif flag == "--airsim_shared_arena":
			result["shared_arena"] = true
	return result


static func _ned(position: Vector3) -> Array:
	return [-position.z, position.x, -position.y]


static func make_vehicle(drone_id: String, position: Vector3, heading: Vector3, target = null) -> Dictionary:
	var result := {"id": drone_id, "position": _ned(position), "yaw": atan2(heading.x, -heading.z)}
	if target is Vector3:
		result["waypoint"] = _ned(target)
	return result


func _exit_tree() -> void:
	if _peer:
		_peer.close()


func _process(_delta: float) -> void:
	var now := Time.get_ticks_msec()
	if _peer == null:
		if now >= _retry_at:
			_connect(now)
		return
	_peer.poll()
	var connection := _peer.get_ready_state()
	if connection == WebSocketPeer.STATE_CLOSED or now - _pending_at > ACK_TIMEOUT_MS and not _pending_type.is_empty():
		_disconnect(now)
		return
	if connection != WebSocketPeer.STATE_OPEN:
		return
	for _packet in range(mini(16, _peer.get_available_packet_count())):
		var packet := _peer.get_packet()
		if _peer.was_string_packet():
			_handle_reply(JSON.parse_string(packet.get_string_from_utf8()))
		else:
			_handle_map(packet)
	if not _pending_type.is_empty() or now < _next_frame_at or not roster_source.is_valid():
		return
	_send_state(now)


func _connect(now: int) -> void:
	_peer = WebSocketPeer.new()
	_peer.inbound_buffer_size = 2 * 1024 * 1024
	_pending_type = "connecting"
	_pending_at = now
	status = "Connecting"
	if _peer.connect_to_url(endpoint) != OK:
		_disconnect(now)


func _disconnect(now: int) -> void:
	_peer.close()
	_peer = null
	_known_ids.clear()
	_trace_context_supported = false
	_pending_type = ""
	connected_drones = 0
	acknowledged_waypoints = 0
	for layer in maps.values():
		layer.queue_free()
	maps.clear()
	_retry_at = now + int(RETRY_SECONDS * 1000)
	if not status.begins_with("AirSim error:"):
		status = "Offline (retrying)"


func _send_state(now: int) -> void:
	var drones: Array = roster_source.call()
	var ids: Array = drones.map(func(row: Dictionary): return row["id"])
	var message_type := "roster" if ids != _known_ids else "state"
	_seq += 1
	var message := {
		"version": 2, "type": message_type, "seq": _seq, "arena": arena_fingerprint, "drones": drones,
	}
	if _trace_context_supported and context_source.is_valid():
		message["context"] = context_source.call()
	if _peer.send_text(JSON.stringify(message)) != OK:
		_disconnect(now)
		return
	_known_ids = ids
	_pending_type = message_type
	_pending_at = now
	_next_frame_at = now + int(STATE_SECONDS * 1000)


func _handle_reply(data) -> void:
	if not data is Dictionary or data.get("version") != 2:
		return
	if data.get("type") == "hello" and _pending_type == "connecting":
		if data.get("arena", "") != arena_fingerprint:
			status = "AirSim error: shared arena does not match the bridge"
			_peer.close()
			return
		_pending_type = ""
		_trace_context_supported = "episode_context_v1" in data.get("capabilities", [])
	elif data.get("type") == "error":
		status = "AirSim error: " + str(data.get("detail", "unknown"))
		_peer.close()
	elif data.get("type") == "ack" and data.get("seq") == _seq:
		_pending_type = ""
		connected_drones = int(data.get("count", 0))
		acknowledged_waypoints = int(data.get("waypoints", 0))
		acknowledged_frames += 1
		status = "%s | %d drones" % ["Mock bridge" if data.get("mock", false) else "AirSim", connected_drones]
		if not arena_fingerprint.is_empty():
			status += " | shared arena"


func _handle_map(packet: PackedByteArray) -> void:
	if packet.size() < 20 or packet.decode_u32(0) != 0x324d434f:
		return
	var stream := packet.decode_u32(4)
	var revision := packet.decode_u32(8)
	var resolution := packet.decode_float(12)
	var count := packet.decode_u32(16)
	if not is_finite(resolution) or resolution <= 0.0 or count > MAX_MAP_ROWS or packet.size() != 20 + count * 20:
		return
	if not maps.has(stream):
		if maps.size() >= MAX_MAP_STREAMS:
			return
		var layer := MapLayers.new()
		layer.name = "OctoMap_%d" % stream
		maps[stream] = layer
		add_child(layer)
		layer.set_free_visible(free_visible)
	maps[stream].apply_packet(packet, revision, count)


func show_free_voxels(enabled: bool) -> void:
	free_visible = enabled
	for layer in maps.values():
		layer.set_free_visible(enabled)
