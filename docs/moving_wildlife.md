# Moving wildlife

The local simulator supports optional procedural low-poly wildlife. Enable **Moving Wildlife** on the Obstacles node in `scenes/swarm_test.tscn`. The Inspector exposes separate bird, squirrel and deer counts. The default is off.

## Wildlife-only debug viewer

## Normal forest with random drone flight

Run the full simulation scene with its three drones, wildlife, trees and live collider overlays without Python training.

```powershell
& "$env:USERPROFILE\Documents\godot.exe" --path . -- --random-forest
```

The drones use the normal navigators with locally sampled routes. Press **R** to stop or resume issuing random drone routes, **P** to pause the whole scene, **G** for the floor grid, **H** for the 3D grid, **C** for collider outlines, **V** for moving occupied voxels and **B** for tree voxels. Amber outlines show trees, pink wildlife and cyan drones. Left-drag orbits, middle-drag pans and the wheel zooms.

For animals, scripted drones, live colliders and voxel grids without training, run

```powershell
& .\.venv\Scripts\python.exe training/debug_viewer.py `
  --godot_path "$env:USERPROFILE\Documents\godot.exe" --inspection
```

In the inspection window, use **G** for the floor grid, **H** for the 3D grid, **C** for collider outlines, **V** for moving occupied voxels, **B** for static tree voxels and **P** to pause motion. Amber outlines show tree colliders, pink shows wildlife, cyan shows drone colliders and red shows occupied moving voxels. Drag to orbit, middle-drag to pan and scroll to zoom. Inspection drones follow scripted paths using the training drone's body collider dimensions.

From PowerShell in the project directory, open the wildlife scene without a training run or checkpoint.

```powershell
& .\.venv\Scripts\python.exe training/debug_viewer.py `
  --godot_path "$env:USERPROFILE\Documents\godot.exe" --wildlife_only
```

Left-drag to orbit, middle-drag to pan and use the mouse wheel to zoom. Add `--seed 42` to change the forest and animal placement. Trees remain visible for inspecting squirrel climbing. The viewer omits the drone swarm and training overlays.

```powershell
& $godot --path . -- --map=forest --moving-obstacles
& .\training\Start-ForestCoverage.ps1 -GodotPath $godot -Device cpu -Parallel 1 -MovingObstacles
```

The Python trainers and evaluators accept `--moving_obstacles` and `--no-moving_obstacles`. Evaluation restores the recorded setting when no override is supplied. The patrol and forest coverage launchers accept `-MovingObstacles` for explicit enablement.

Birds follow bounded airborne loops with flapping wings. Squirrels climb up and down selected tree trunks. The standard map adds trees for squirrels when needed. Deer follow ground-level loops. Seeded phases and placement repeat on a matching reset seed and episode sequence. Crowded maps can place fewer animals than requested.

For training, birds and squirrels use two fixed boxes each and deer use three. Bird wings flap visually while the collision box represents their average span. Each physics tick checks the boxes' conservative world-aligned voxel bounds. The voxel layer is rebuilt for an animal only when those bounds change. Navigation and sensor occlusion consult this layer. Occupancy counts handle overlapping animals and static geometry without deleting previous visits or heat. The mission denominator remains based on static geometry.

The normal safety observation prioritizes moving obstacles within 8 units in the existing obstacle slots, independent of visual model. Drone clearance checks use distances to the simplified boxes for nearby wildlife. Forecasts translate the current pose using velocity and do not predict future turns or wing animation. Immediate segment checks calculate exact distance to the current fixed-orientation boxes. Godot bumper collision callbacks also remain active. Moving-obstacle observation schemas include `_moving_obstacles_v5`, requiring a fresh compatible checkpoint. The conservative voxel bounds can include empty space around rotated boxes.

Motion is analytic and does not avoid trees, terrain, other animals or no-fly zones along every segment. Wildlife is currently local-only and is not mirrored into a shared AirSim arena. Real-world safety requires separate validation.

Run the seeded motion and reset check with

```powershell
& $godot --headless --path . --script res://training/tests/wildlife.gd
```

See [wildlife avoidance validation](wildlife_avoidance_results.md) for the PPO comparison and limitations.


## Observation and safety audit

Normal mode exposes up to three obstacle tracks, each with relative position, relative velocity, closing speed and closest-approach distance. Moving obstacles within 8 units take priority. The policy sees simulator truth for wildlife velocity, subject to configured observation noise and normalization. Slots can still omit additional animals. The controller uses a body's published velocity when available and otherwise uses its obstacle tag estimate. Older wildlife checkpoints are incompatible.

Coverage uses proximity, closing-speed, distance-progress and transit near-miss shaping after a move finishes. Patrol currently uses heat and revisit rewards, collision penalties and rejected/aborted move penalties, without the continuous proximity and closing-speed terms. Route missions also lack those continuous terms. Reward sufficiency for learned avoidance is unverified.

An optional `obstacle_risk_weight` adds a cost on every shared reward tick for all missions, including holds. It defaults to zero. The cost uses the strongest nearby obstacle's squared surface closeness, multiplied by one plus normalized positive closing speed. This is a simulator-truth training signal and its effectiveness requires held-out evaluation. For adjacent actions with observation ages enabled, the `ages_v2` schema places ages before the final 27 exact mask bits.

The planner checks continuous relative linear motion against simplified body surfaces, using an estimated edge travel time. Static voxel checks and collision callbacks provide additional protection. Active movement aborts forecast up to one second using current obstacle velocity. The forecast assumes fixed orientation and constant velocity. Turning, acceleration, wind and finite drone geometry can still invalidate the forecast. An unsafe hold can still be forced when no safe move is available, and a stationary drone can be struck. Estimated safety mode uses delivered occupied voxels with zero obstacle velocity and bypasses the normal active abort, so it cannot identify moving wildlife from tracks.

Run the deterministic crossing test with

```powershell
& "$env:USERPROFILE\Documents\godot.exe" --headless --path . --script res://training/tests/wildlife_crossing.gd --quit-after 120
```

The test checks velocity in observations and distinguishes approaching, stationary and receding obstacles in a synthetic forecast. The moving-forest Godot/Python integration smoke test also passed with three agents and finite observations and rewards. The full project suite passed 65 Python tests and the wildlife checks, then failed at domain randomization prediction/idle stationkeeping. Full system validation remains incomplete.

To establish learned avoidance, evaluate held-out crossing encounters with matched random and PPO policies, logging proposed unsafe actions, interventions, contacts, clearance and mission return. Measure policy behavior separately from safety-filter outcomes.

The forest coverage launcher accepts `-ObstacleRiskWeight`, `-RolloutSteps`, `-LearningRate` and `-EntropyCoefficient`. Obstacle risk is an opt-in cost per reward tick. Its scale depends on the sync interval.
