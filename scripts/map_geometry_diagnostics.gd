extends RefCounted

const FACES := [Vector3i.RIGHT, Vector3i.LEFT, Vector3i.UP, Vector3i.DOWN, Vector3i.BACK, Vector3i.FORWARD]

# Truth-only diagnostics. Face connectivity matches the connected components
# of the guarded diagonal graph because each diagonal requires free faces.
static func measure(grid, drones: Array, clearances: Array = [], obstacle_positions: Array = []) -> Dictionary:
	var size: Vector3i = grid.grid_size
	var free_count := 0
	var interior_candidates := 0
	var candidate_counts := {}
	var smallest_clearance := INF
	for clearance in clearances:
		candidate_counts[float(clearance)] = 0
		smallest_clearance = minf(smallest_clearance, float(clearance))
	for x in range(size.x):
		for y in range(size.y):
			for z in range(size.z):
				var cell := Vector3i(x, y, z)
				if not grid.is_cell_strictly_free(cell):
					continue
				free_count += 1
				if x > 0 and y > 0 and z > 0 and x < size.x - 1 and y < size.y - 1 and z < size.z - 1:
					interior_candidates += 1
				if not candidate_counts.is_empty():
					var position: Vector3 = grid.grid_to_world(cell)
					var nearest_squared := INF
					for obstacle_position: Vector3 in obstacle_positions:
						nearest_squared = minf(nearest_squared, position.distance_squared_to(obstacle_position))
						if nearest_squared < smallest_clearance * smallest_clearance:
							break
					for clearance in candidate_counts:
						if nearest_squared >= float(clearance) * float(clearance):
							candidate_counts[clearance] += 1
	var queue: Array[Vector3i] = []
	var visited := {}
	var valid_starts := 0
	for drone in drones:
		var cell: Vector3i = grid.world_to_grid(drone.global_position)
		if grid.is_cell_strictly_free(cell):
			valid_starts += 1
			if not visited.has(cell):
				visited[cell] = true
				queue.append(cell)
	var head := 0
	while head < queue.size():
		var cell := queue[head]
		head += 1
		for offset: Vector3i in FACES:
			var neighbor := cell + offset
			if not visited.has(neighbor) and grid.is_cell_strictly_free(neighbor):
				visited[neighbor] = true
				queue.append(neighbor)
	# Width of the free run containing the centerline, at one cell above
	# the floor. Report as a proxy for corridor width, in world units.
	var center_z := size.z / 2
	var min_width := size.z
	var width_sum := 0
	for x in range(size.x):
		var y := mini(1, size.y - 1)
		var width := 0
		if grid.is_cell_strictly_free(Vector3i(x, y, center_z)):
			width = 1
			for direction in [-1, 1]:
				var z: int = center_z + direction
				while z >= 0 and z < size.z and grid.is_cell_strictly_free(Vector3i(x, y, z)):
					width += 1
					z += direction
		min_width = mini(min_width, width)
		width_sum += width
	var volume := size.x * size.y * size.z
	var valid_candidates: Array[int] = []
	for clearance in clearances:
		valid_candidates.append(int(candidate_counts[float(clearance)]))
	return {
		"grid_cells": volume, "free_cells": free_count,
		"reachable_cells": visited.size(), "reachable_volume": visited.size() * pow(float(grid.cell_size), 3),
		"free_fraction": float(free_count) / maxi(1, volume),
		"interior_free_candidates": interior_candidates,
		"clearance_valid_candidates_by_drone": valid_candidates,
		"valid_actual_starts": valid_starts,
		"centerline_min_width": min_width * float(grid.cell_size),
		"centerline_mean_width": float(width_sum) / maxi(1, size.x) * float(grid.cell_size)
	}
