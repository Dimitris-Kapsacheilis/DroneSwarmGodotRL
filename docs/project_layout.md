# Project Layout

## Runtime

| Location | Ownership |
| --- | --- |
| `project.godot`, `scenes/launch.tscn` | Godot project and mode selection. The local simulator is the default. |
| `scenes/swarm_test.tscn`, `scenes/swarm_test.gd` | Standard world and trainable scene configuration. The open and cluttered variants use the same scene. |
| `scenes/sandbox.tscn` | Interactive sensor, camera, flight, and map checks on the same core simulator. |
| `scenes/airsim/octomap_viewer.tscn` | Optional standalone AirSim/OctoMap viewer. The sandbox can also use the shared OctoMap receiver. |
| `scripts/swarm_controller.gd` | Swarm lifecycle, spawn positions, and shared episode failure. |
| `scripts/ai_controller_3d.gd`, `scripts/navigator.gd` | Controller state, action orchestration, and waypoint execution. |
| `scripts/drone_observations.gd`, `scripts/drone_safety.gd` | Observation construction and dynamic clearance calculations. |
| `scripts/drone_rewards.gd`, `scripts/drone_episode_metrics.gd` | Reward calculation and terminal reporting. Stateless helpers use the controller's existing state. |
| `scripts/grid_manager.gd`, `scripts/missions/` | Occupancy, sensors, coverage, patrol heat, and trail rendering. |
| `addons/godot_rl_agents/` | Vendored bridge with project-specific sync, terminal metrics and macro decision readiness. |

Change a mission's scoring in the mission and controller code, not in the Python evaluator. Changes to observation order, action meanings, or simulation timing can change the behavior of an existing checkpoint even if its tensor shapes still match.

## Training, Replay And Tests

| Start here | Use |
| --- | --- |
| `training/Start-Patrol.ps1` | Standard patrol training. Uses `train_sb3.py` and the macro collector in `macro_ppo.py`. |
| `training/training_options.py`, `training/training_environment.py`, `training/training_export.py` | Training arguments, simulator lifecycle, and model export used by `train_sb3.py`. |
| `training/Test-Patrol.ps1` | Headless evaluation or rendered replay. Uses `evaluate.py` and restores the recorded environment settings. |
| `training/Test-Project.ps1` | Python unit tests, Godot grid and avoidance checks, and Godot/Python integration. Add `-Render` to test the trail and sandbox UI. |
| `training/tests/` | Automated fixtures; not required by the exported game. |
| `training/contracts.py`, `training/checkpoints.py` | Simulator contract validation and checkpoint identities. |
| `training/benchmark.py`, `training/experiments/` | Matched trial validation and experiment manifests. |
| `training/freeze_benchmark.py` | Checkpoint selection from complete validation results. |
| `scripts/missions/route_mission.gd` | Seeded following and formation simulation state and scoring. |
| `training/trace_readiness.py` | Offline trace review with no hardware transport. |
| `training/legacy/`, `scripts/legacy/` | Archived experiments and the disconnected voxel snapshot logger. |

The older root trainer, `stable_baselines3_example.py` and `run_inference.py` remain available for old workflows. Use the launchers above for new runs. See [training setup](training_setup.md) and the [RL interface](rl_interface.md) before changing an experiment.

## Generated Files

- **Current runs:** `training/runs/<run>/`; evaluation reports are in `training/runs/evaluation/<run>/`. Keep checkpoints with `parameters.txt` and the metrics.
- **New Godot exports:** `exports/`. The presets target this directory, which Git and Godot's importer ignore. The pre-existing root executables, packs and Mac app are historical builds, not the current source.
- **Older runs:** `logs/`. Existing files stay in place; new files there are ignored. Don't use these builds or checkpoints as current baselines without matching their environment.
- **Local caches and test logs:** `.venv/` and `.godot/`. The test launcher puts Godot logs in `.godot/project_checks/`.

Run the checks from any PowerShell directory:

```powershell
& "$env:USERPROFILE\Documents\GitHub\DroneSwarmGodotRL\training\Test-Project.ps1" -Render
```

Omit `-Render` on a headless machine. Add `-GodotPath C:\path\to\godot.exe` or `-Port 49162` to override the defaults. The render checks need a graphics-capable Godot session.
