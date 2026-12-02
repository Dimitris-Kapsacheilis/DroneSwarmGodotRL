extends Node
class_name WaypointManager

enum MissionState { IDLE, WAITING_FOR_MAP, SENDING_WAYPOINT, WAITING_FOR_ARRIVAL, COMPLETED }

@export var waypoint_sender: WaypointSender
@export var octomap_receiver: OctoMapReceiver
@export var drone: Node3D
@export var arrival_radius_m := 0.5
@export var waypoint_timeout_seconds := 65.0
@export var waypoints: Array[Vector3] = [
	Vector3(5.0, 5.0, 0.0),
	Vector3(10.0, 5.0, 0.0),
	Vector3(10.0, 5.0, 5.0)
]

var state := MissionState.IDLE
var current_waypoint_index := 0
var arrival_deadline_msec := 0


func _ready() -> void:
	if waypoint_sender != null:
		waypoint_sender.position_received.connect(_on_position_received)


func start_mission() -> void:
	if state != MissionState.IDLE and state != MissionState.COMPLETED:
		return
	if waypoint_sender == null or octomap_receiver == null or waypoints.is_empty():
		push_error("[WaypointManager] Assign a sender, map receiver, and waypoints.")
		return

	current_waypoint_index = 0
	state = MissionState.WAITING_FOR_MAP
	print("[WaypointManager] Waiting for a complete OctoMap and AirSim controller")


func _process(_delta: float) -> void:
	match state:
		MissionState.WAITING_FOR_MAP:
			if octomap_receiver.has_complete_map and waypoint_sender.controller_ready:
				state = MissionState.SENDING_WAYPOINT
		MissionState.SENDING_WAYPOINT:
			var target := waypoints[current_waypoint_index]
			if not waypoint_sender.send_waypoint(target):
				state = MissionState.IDLE
				push_error("[WaypointManager] UDP send failed")
				return
			arrival_deadline_msec = Time.get_ticks_msec() + int(waypoint_timeout_seconds * 1000)
			state = MissionState.WAITING_FOR_ARRIVAL
			print("[WaypointManager] Sent waypoint ", current_waypoint_index, " at ", target)
		MissionState.WAITING_FOR_ARRIVAL:
			if Time.get_ticks_msec() >= arrival_deadline_msec:
				state = MissionState.IDLE
				push_error("[WaypointManager] Timed out waiting for AirSim to reach the waypoint")


func _on_position_received(position: Vector3) -> void:
	if drone != null:
		drone.global_position = position
	if state != MissionState.WAITING_FOR_ARRIVAL:
		return
	if position.distance_to(waypoints[current_waypoint_index]) > arrival_radius_m:
		return

	current_waypoint_index += 1
	if current_waypoint_index == waypoints.size():
		state = MissionState.COMPLETED
		print("[WaypointManager] All waypoints reached")
	else:
		state = MissionState.SENDING_WAYPOINT
