extends RefCounted

const MIN_REVISIT_STRENGTH := 0.2

class SensorReading:
	var strength: float
	var drone_ids: Array[int] = []

var cells: Dictionary = {}
var elapsed := 0.0
var score_integral := 0.0
var heat_percent := 0.0
var total_heat := 0.0
var warm_fraction_integral := 0.0
var team_heat_gain := 0.0
var revisit_events := 0
var revisit_seconds := 12.0
var _last_seen: Dictionary = {}
var _revisited: Dictionary = {}
var _drone_heat_gains: Dictionary = {}
var _sensor_readings: Dictionary = {}
var _collecting_readings := false
var _heat_seconds := 0.0
var _next_expiry := INF

func mean_cold_percent() -> float:
	if elapsed <= 0.0:
		return 100.0
	return 100.0 * clampf(1.0 - warm_fraction_integral / elapsed, 0.0, 1.0)

func add_heat(cell: Vector3i, strength: float, decay_seconds: float) -> float:
	var expires := elapsed + strength * decay_seconds
	var old_expiry: float = cells.get(cell, elapsed)
	if expires > old_expiry:
		cells[cell] = expires
		_heat_seconds += expires - old_expiry
		total_heat = _heat_seconds / decay_seconds
		_next_expiry = minf(_next_expiry, expires)
		return (expires - old_expiry) / decay_seconds
	return 0.0

func begin_sensor_sample() -> void:
	_sensor_readings.clear()
	_collecting_readings = true

func offer_sensor_heat(drone_id: int, cell: Vector3i, strength: float, decay_seconds: float) -> void:
	if strength >= MIN_REVISIT_STRENGTH:
		var last_seen: float = _last_seen.get(cell, elapsed)
		if elapsed - last_seen >= revisit_seconds - 0.000001:
			revisit_events += 1
			_revisited[cell] = true
		_last_seen[cell] = elapsed
	if not _collecting_readings:
		var gain := add_heat(cell, strength, decay_seconds)
		team_heat_gain += gain
		_credit_drone(drone_id, gain)
		return
	if elapsed + strength * decay_seconds <= float(cells.get(cell, elapsed)):
		return
	var best: SensorReading = _sensor_readings.get(cell)
	if best == null:
		best = SensorReading.new()
		best.strength = strength
		best.drone_ids.append(drone_id)
		_sensor_readings[cell] = best
	elif strength > best.strength:
		best.strength = strength
		best.drone_ids.assign([drone_id])
	elif strength == best.strength and not best.drone_ids.has(drone_id):
		best.drone_ids.append(drone_id)

func finish_sensor_sample(decay_seconds: float) -> void:
	# Apply one real heat increase per voxel, independent of drone iteration order.
	for cell in _sensor_readings:
		var best: SensorReading = _sensor_readings[cell]
		var gain := add_heat(cell, best.strength, decay_seconds)
		team_heat_gain += gain
		var share := gain / best.drone_ids.size()
		for drone_id in best.drone_ids:
			_credit_drone(drone_id, share)
	_sensor_readings.clear()
	_collecting_readings = false

func get_drone_heat_gain(drone_id: int) -> float:
	return _drone_heat_gains.get(drone_id, 0.0)

func revisited_percent(traversable_count: int) -> float:
	return 100.0 * _revisited.size() / maxi(1, traversable_count)

func _credit_drone(drone_id: int, gain: float) -> void:
	if gain > 0.0:
		_drone_heat_gains[drone_id] = get_drone_heat_gain(drone_id) + gain

func forget_cell(cell: Vector3i, decay_seconds: float) -> void:
	_last_seen.erase(cell)
	_revisited.erase(cell)
	if not cells.has(cell):
		return
	_heat_seconds = maxf(0.0, _heat_seconds - (float(cells[cell]) - elapsed))
	cells.erase(cell)
	if cells.is_empty():
		_heat_seconds = 0.0
		_next_expiry = INF
	total_heat = _heat_seconds / decay_seconds

func get_heat(cell: Vector3i, decay_seconds: float) -> float:
	return clampf((cells.get(cell, elapsed) - elapsed) / decay_seconds, 0.0, 1.0)

func advance(seconds: float, decay_seconds: float, traversable_count: int) -> void:
	var until := elapsed + seconds
	var warm_seconds := seconds * cells.size()
	var integral: float
	# All live cells cool at the same rate until the next expiry.
	if until < _next_expiry:
		integral = seconds * (_heat_seconds - warm_seconds * 0.5)
		_heat_seconds = maxf(0.0, _heat_seconds - warm_seconds)
	else:
		integral = 0.0
		warm_seconds = 0.0
		_heat_seconds = 0.0
		_next_expiry = INF
		var expired: Array[Vector3i] = []
		for cell in cells:
			var expiry: float = cells[cell]
			var remaining := expiry - elapsed
			var live_time := minf(remaining, seconds)
			warm_seconds += live_time
			integral += live_time * (remaining - live_time * 0.5)
			if expiry <= until:
				expired.append(cell)
			else:
				_heat_seconds += expiry - until
				_next_expiry = minf(_next_expiry, expiry)
		for cell in expired:
			cells.erase(cell)
	elapsed = until
	total_heat = _heat_seconds / decay_seconds
	update_percentage(traversable_count)
	if traversable_count > 0:
		score_integral += integral / (decay_seconds * traversable_count)
		warm_fraction_integral += warm_seconds / traversable_count

func update_percentage(traversable_count: int) -> void:
	heat_percent = 100.0 * total_heat / traversable_count if traversable_count > 0 else 0.0

func reset() -> void:
	cells.clear()
	elapsed = 0.0
	score_integral = 0.0
	heat_percent = 0.0
	total_heat = 0.0
	warm_fraction_integral = 0.0
	team_heat_gain = 0.0
	revisit_events = 0
	_last_seen.clear()
	_revisited.clear()
	_drone_heat_gains.clear()
	_sensor_readings.clear()
	_collecting_readings = false
	_heat_seconds = 0.0
	_next_expiry = INF
