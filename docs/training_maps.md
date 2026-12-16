# Training maps

The default map is `standard`. The `forest` map generates a dense stand of low-poly 3D conifers with trunks, layered crowns, and a green ground surface. Trunks and crowns have box colliders that are also registered with the navigation grid. The boxes conservatively approximate the visible trees.

## Godot

Open `scenes/swarm_test.tscn`, select **Obstacles**, and set **Training Map → Training Map** to `forest`. Set **Forest Seed** for a repeatable layout and **Forest Spacing** to change the average distance between trees in world units. Smaller spacing gives a denser forest. Save the scene to retain editor settings.

The same Inspector group exposes tree dimensions.

| Property | Default | Meaning |
| --- | --- | --- |
| Forest Height Fraction | 0.8 | Mean height relative to the map's vertical extent |
| Forest Height Variation | 0.1 | Maximum proportional variation around that mean |
| Forest Crown Width Min / Max | 2.2 / 3.2 | Crown diameter range in world units |

These are exported properties on `ObstacleSpawner` and can also be set from GDScript before calling `reset_obstacles()`. Heights are capped at the map ceiling. With a 30-unit map, the default mean is 24 units, with a range of 21.6–26.4.

Trees are static obstacles on the same collision layer as other structures. Drone collisions use the existing obstacle episode termination and penalty. Occupied tree voxels are excluded from the traversable voxel total and cannot earn coverage or patrol heat.

Sensor scans check visibility through the occupied voxel grid. Free voxels behind a trunk or crown receive no coverage or heat until a drone has a clear line of sight. The box colliders determine the occlusion footprint, so it can be slightly larger than the visible foliage. Virtual no-fly zones do not cast shadows.

For a one-off run from a terminal, use the scene directly.

```powershell
& $godot --path . res://scenes/swarm_test.tscn -- --map=forest
```

Use `--map=standard` to select the standard map. The command-line selection applies to this scene launch.

## Training and evaluation

```powershell
& .\training\Start-Patrol.ps1 -Scenario forest -Device cpu -Render
& .\.venv\Scripts\python.exe training\train_sb3.py --godot_path $godot --scenario forest --mission coverage --timesteps 50000
& .\training\Test-Patrol.ps1 -Run RUN_NAME -Scenarios forest -CompareRandom -CompareIdle
```

Replace `RUN_NAME` with the training run directory name. Set `$godot` to the Godot executable path as described in [Training Setup](training_setup.md). Training uses the run seed for the forest layout; evaluation seeds select repeatable layouts. The forest scenario replaces the standard random obstacles and disables random no-fly zones during training and evaluation. Use the same evaluation seeds and settings when comparing policies.
