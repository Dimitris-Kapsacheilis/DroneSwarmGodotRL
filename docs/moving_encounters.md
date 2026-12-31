# Generic moving encounters

The forest launcher supports opt-in fixed-orientation moving boxes and spheres. They are independent of procedural wildlife, which remains available through `-MovingObstacles`. Both can be enabled together. The simulator publishes each obstacle's position and instantaneous velocity and updates its occupied voxels as it moves.

## Modes

- `off` is the default.
- `mixed` places two to six boxes and spheres on seeded sinusoidal lanes.
- `crossing` requests four boxes and preferentially places drone starts near future points on their paths. The usual spawn clearance and separation checks still apply. The mode cannot guarantee a targeted start in every map.

Lane centers, axes, speeds, phases, dimensions and heights vary. Candidate paths are checked against occupied voxels. Placement searches broaden to higher altitudes when low lanes are blocked. The episode geometry record contains requested and placed box counts and the number of targeted starts. Inspect these counts when assessing exposure. A requested encounter can fail to fit.

## Training and evaluation

~~~powershell
./training/Start-ForestCoverage.ps1 -MovingEncounters crossing -Parallel 4 -Device cpu -Steps 10000 -ExperimentName crossing
./training/Test-ForestCoverage.ps1 -Run PATH_TO_RUN -Checkpoint final_model.zip -Seeds 98765,98766,98767 -Episodes 1 -Headless
~~~

Evaluation restores the recorded encounter setting from the run. Use held-out seeds and compare matched idle, random or sweep baselines via `Test-Patrol.ps1` with the run's coverage scenario. Reports include moving-obstacle contacts, proximity samples and minimum clearance alongside coverage and intervention metrics. Proximity measurements depend on sampled poses and are not a continuous collision guarantee.

The targeted Godot tests are `moving_encounters.gd` for repeatable placement, motion, valid targeted starts and voxel updates, and `moving_box_crossing.gd` for an independent physics overlap check against the drone's collision shape. Both run in `Test-Project.ps1`.

These synthetic encounters establish integration and provide a controlled training distribution. They do not establish learned avoidance, performance on arbitrary motion, or physical flight safety. Evaluate multiple independently trained checkpoints on held-out maps, compare matched baselines, and inspect intervention and coverage outcomes.
