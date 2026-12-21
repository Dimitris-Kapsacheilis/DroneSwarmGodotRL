# Training maps

## Viewing a trained forest agent

From the repository root, run ` .\training\Test-ForestCoverage.ps1` without the leading space. It selects the latest forest run with `best_model.zip`, opens Godot for deterministic inference, and saves episode metrics and cumulative reward plots under `training/runs/evaluation/`.

Use `-Run RUN_NAME` to select a run, `-Checkpoint interrupted_model.zip` to test the last interrupted save, `-Headless` to skip the window, and `-Seeds 101,202,303` for multiple maps. The best checkpoint is selected by rolling training return. Compare checkpoints on held-out seeds to assess generalization.

Plot an existing training run with `.\.venv\Scripts\python.exe training/plot_run.py training/runs/RUN_NAME`. TensorBoard shows optimizer and rollout metrics with `.\.venv\Scripts\tensorboard.exe --logdir training/runs`.

For forest coverage, `Start-ForestCoverage.ps1` rewards each new voxel by `CoverageRewardTotal / traversable_voxels`. The default total is 2,500 per drone for discovering the full map. NFZ, obstacle and teammate collisions each cost 5,000, and coverage completion adds 5,000 per drone. Other shaping penalties retain their defaults.

Use `-EpisodeTicks 10000` to set the episode limit and `-Steps 10000000` to set the total training decision budget. For example `& .\training\Start-ForestCoverage.ps1 -EpisodeTicks 6000 -Steps 1000000`.

Random forest defaults span 8–80 trees, heights of 15–98% of map height and crown diameters of 0.8–5.5 world units. Placement may yield fewer trees when space is limited.

The default map is `standard`. The `forest` map generates a dense stand of low-poly 3D conifers with trunks, layered crowns, and a green ground surface. Trunks and crowns have box colliders that are also registered with the navigation grid. The boxes conservatively approximate the visible trees.

By default each episode samples new tree positions, heights, crown widths and a tree count between 28 and 55. The forest seed controls the repeatable sequence. Set **Randomize Forest Each Episode** to false for the fixed layout based on spacing. Count bounds and dimension ranges are adjustable in the Inspector. Placement retries avoid overlapping crowns and the launch area, so very dense settings may place fewer trees than requested.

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

## Forest coverage with blocking NFZs

The forest preset disables NFZs by default. Override it with `--nfz_count` and use `--nfz_training block`. Checkpoint evaluation with `--match_run` restores the recorded count.

```powershell
& .\.venv\Scripts\python.exe training\train_sb3.py --godot_path $godot --device cpu `
    --scenario forest --mission coverage --action_mode local_step --nfz_training block `
    --nfz_count 2 --ppo_preset small --max_episode_timesteps 3600 --timesteps 500000 `
    --speedup 1 --viz --experiment_name forest_coverage_local_block
```

`local_step` selects one local destination per decision, up to two cells per axis. The blocking mode rejects routes through NFZs. This is a starting configuration and its performance has not been established by a full training run.
# Unvisited coverage markers

In the Godot coverage view, magenta cubes mark free cells that have not been visited. The HUD defaults to **Unvisited: Auto 80%**, which displays them once coverage reaches 80%. Choose **Always** or **Off** in the same menu to override it. Markers remain visible through trees and update twice per second. Obstacles and no-fly cells are excluded.
