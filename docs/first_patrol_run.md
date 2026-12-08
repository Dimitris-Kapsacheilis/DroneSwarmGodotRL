# First Patrol Run

Run these commands from the repository root in PowerShell. Open the project once in Godot 4.3 to import assets and leave AirSim disabled.

## 1. Set Up

```powershell
if (-not (Test-Path .venv\Scripts\python.exe)) { py -3.11 -m venv .venv }
$python = ".\.venv\Scripts\python.exe"
$godot = Join-Path $env:USERPROFILE "Documents\godot.exe"
& $python -m pip install -r training\requirements.txt
```

## 2. Smoke Test And Train

```powershell
& .\training\Start-Patrol.ps1 -Smoke -Device cpu
& .\training\Start-Patrol.ps1 -Steps 200000 -Experiment patrol_v01
.\.venv\Scripts\tensorboard.exe --logdir training\runs
```

The smoke test checks one PPO update. Both commands use the regular map with obstacles and no-fly zones. A full patrol episode lasts up to 90 simulated seconds. The macro collector finishes the current episode before updating.

The optional controller experiments below use these separate settings:

```powershell
$shared = @("--godot_path", $godot, "--mission", "patrol", "--sensor_shape", "cone",
    "--cone_length_voxels", "5", "--heat_decay_seconds", "300", "--heat_distance_falloff", "1",
    "--mpc_prediction_horizon", "6", "--mpc_execution_steps", "1",
    "--action_repeat", "4", "--max_episode_timesteps", "1200")
```

Each run gets a unique directory under `training/runs/`. Keep the settings, episode and progress logs, TensorBoard events, and checkpoints together. See [Run Diagnostics](training_setup.md#run-diagnostics) for the contents of each file.

`best_model.zip` updates when the rolling mean training return reaches a new high after completed episodes. `best_model_history.txt` records when each best was saved and its exact path. If Windows locks the file, the new best is saved with its step number in the filename. Periodic checkpoints default to every 10,000 agent transitions. Press Ctrl+C once and wait for `interrupted_model.zip` to finish saving. The best file is kept separately. A force quit leaves the snapshots already on disk. Evaluate the best and latest checkpoints on the same held-out scenarios before choosing between them.

## 3. Evaluate The Checkpoint

```powershell
$test = "$env:USERPROFILE\Documents\GitHub\DroneSwarmGodotRL\training\Test-Patrol.ps1"
& $test -Run RUN_NAME -CompareRandom -CompareIdle
```

Replace `RUN_NAME` with the training folder name. The evaluator restores the run settings and writes PPO, stationary and seeded uniform-random results under `training/runs/evaluation/<run>/`. Start with `summary.txt`; use `episodes.csv` to check seed-by-seed results. The stationary reference keeps each drone at its starting voxel. Random commands use the same action space and safety checks as PPO. Add `-Render` to watch a checkpoint; see the [checkpoint guide](training_setup.md#verify-a-checkpoint).

Compare mean heat percentage (higher is better), mean cold percentage (lower is better), and failures and episode length. Mean cold percentage measures the fraction of traversable voxel-time at zero heat, including never-observed voxels. Read it alongside failures because an early termination shortens the scoring window.

## 4. Compare Later Runs

Name your next experiment `patrol_v02` and change one training variable at a time. Evaluate that run on the same held-out seeds and compare per-seed results. You can pass an intermediate snapshot such as `-Checkpoints checkpoints/patrol_macro_10000_steps.zip,final_model.zip` to see when PPO began improving.

To compare trainers or network sizes with the Python CLI, use a different experiment name and keep the environment flags fixed.

## 5. Try Short Relative Moves

When `busy_action_pct` or `rejected_moves` is high, try a fresh `local_step` run. This mode reduces the action to one short relative move per decision. It does not load an old waypoint checkpoint.

```powershell
& $python training\train_sb3.py @shared --scenario standard --action_mode local_step --ppo_preset large --seed 1 --experiment_name patrol_standard_local --timesteps 100000
```

Leave `--action_repeat 4` in `$shared`. Pass `--action_mode local_step` to `evaluate.py` as well. Check `started_move_pct` and the rejection counts during training and in deterministic evaluation. A policy that moves only when sampling noise is added can have a healthy training return and still do poorly on evaluation. Compare heat, cold time and failures rather than training return between builds with different rewards.

The 1,200-step setting in `$shared` at repeat 4 covers about 80 simulated seconds. Weaker heat can expire during a trial, but a fully heated voxel takes 300 seconds to cool. Keep the cap and heat lifetime fixed when comparing policies. Compare mean heat and mean cold over the full trial, and report how often each controller reaches the cap without a failure.

## 6. Compare Seven Discrete Actions

To compare the simpler six-direction-plus-hold controller, start a new run:

```powershell
& $python training\train_sb3.py @shared --scenario standard --action_mode discrete --ppo_preset large --seed 1 --experiment_name patrol_standard_discrete --timesteps 100000
```

Pass `--action_mode discrete` to `evaluate.py` for that checkpoint. Use the same episode length, map settings, repeat, and held-out seeds as the continuous policy. Watch whether deterministic `started_move_pct` rises while static and dynamic rejection counts fall. In Godot editor mode, select **RL Action Mode** on the swarm scene root before starting the game.

## 7. Try Bounded Routes

Use `--action_mode bounded_routes --mpc_prediction_horizon 20 --mpc_execution_steps 3 --action_repeat 8` to train a fresh model that chooses one of 19 world-bounded routes. It can still propose routes through NFZs or obstacles and receive rejection feedback. Leave the existing `trajectory` mode selected to train absolute waypoint coordinates instead.

Repeat 8 gives the drone twice as many simulation ticks between decisions as repeat 4. It does not force the previous batch to finish. Check `busy_action_pct` rather than assuming it is zero. When comparing both repeats over the same 80 simulated seconds, set the episode cap to 1,200 at repeat 4 and 600 at repeat 8. The training transition budget is separate from simulated episode duration.
