# Moving safety forecasts

The truth-mode clearance check compares the drone segment with a hazard moving at its latest measured velocity. Tagged hazards also report acceleration and angular speed from successive physics transforms. A rotating shape uses its declared bounding sphere for the forecast. This requires the tag radius to enclose the entire collision shape at every orientation.

The acceleration allowance is a heuristic. It uses half the measured acceleration times elapsed forecast time squared, with acceleration capped at 10 world units per second squared and the allowance capped at 3 world units. Measurements can be noisy and future maneuvers can exceed this allowance. The cap limits unnecessary rejections and provides no guarantee of collision avoidance.

Estimated-mode directional checks use the continuous relative segment formed from delivered positions and velocities. They do not read hazard transforms, acceleration or angular speed. The current voxel-only obstacle estimator reports zero velocity, so it cannot predict unseen motion. A tracked obstacle estimator and independently validated uncertainty bounds are needed for deployment.

When a waypoint coincides with the vehicle position, the rotor model continues integrating braking. Forecasts and execution share this step. Simulation checks alone do not establish flight safety.
