# Training Setup

## Live coverage viewer

For a checkpoint-free view of just the moving wildlife and its trees, use the [wildlife-only viewer](moving_wildlife.md).

Switch between Boustrophedon, deterministic PPO, sampled PPO and random actions while the rendered Godot scene runs. A separate controls window provides pause and reset. Switching preserves the current scene and coverage. Reset starts the same map again. Closing the controls window ends the session. The viewer performs inference only and does not write benchmark results or train a model.

```powershell
$run = 'training/runs/forest_coverage_block_20261217_182729_3bce5f'
& .\.venv\Scripts\python.exe training/debug_viewer.py `
  --run $run --model "$run/best_model.zip" `
  --godot_path "$env:USERPROFILE\Documents\godot.exe" --seed 8000010
```

The viewer requires an adjacent26 coverage checkpoint. Use `--speedup 4` for faster simulation or `--policy_seed` to change the random seed. Reset for a fresh visual comparison.

See [First Patrol Run](first_patrol_run.md) for a complete PowerShell workflow and a paired comparison against the stationary reference.

## Launch And Record

Use Python 3.11 and Godot 4.3. See the [README](../README.md) for installation. From PowerShell:

```powershell
$godot = "C:\path\to\godot.exe"
$python = ".\.venv\Scripts\python.exe"
& .\training\Start-Patrol.ps1 -GodotPath $godot -Steps 500000
& $python training\train_sb3.py --godot_path $godot --mission coverage --sensor_shape box --timesteps 500000
.\.venv\Scripts\tensorboard.exe --logdir training\runs
```

Each launch gets a unique directory. `parameters.txt` records the seed, CLI options, package versions, Git revision, effective settings reported by Godot, and PPO hyperparameters. `episodes.monitor.csv` records each drone's return, episode length, coverage, patrol heat, and termination metrics. A swarm episode contributes three rows. Use `-ResumeFrom` in the patrol launcher or `--resume_model_path` in Python to continue a checkpoint. Keep the action and observation layouts compatible. If you change the mission settings, treat it as a new experiment.

`train_sb3.py` defaults to `--ppo_preset large` for fresh models. It matches the older trainer's separate 512×512 policy and value networks, 2,048 rollout steps per agent, 2,048 minibatch size, four update epochs, entropy coefficient 0.015, and learning rate decay from 0.0001 to 0.00001. Use `--ppo_preset small` for the previous lightweight configuration. `--n_steps` overrides the preset for short smoke runs. The trainer records the effective settings. Resume preserves the checkpoint's architecture and training settings.

Trajectory policies use raw simulator observations and rewards, with an autoregressive GRU after the policy MLP. Other modes use observation normalization with the large preset and reward normalization with tick-based PPO. Best, periodic, interrupted, and final checkpoints embed their saved normalization statistics. The trainer and evaluator also recognize matching older `*_vec_normalize.pkl` sidecars. Keep the sidecar with an older checkpoint. Evaluation and replay freeze the saved statistics. Use Python checkpoint inference for trajectory models. The feed-forward ONNX exporter supports the other modes.

The rollout table includes `busy_action_pct` (policy decisions ignored while a drone was already following a path), `rejected_moves`, and `safety_aborts`. For a fair preset comparison, keep scenario, seeds, action repeat, waypoint settings, and training budget fixed. Compare held-out heat, cold time, and failures alongside return. A larger network does not guarantee improvement.

Patrol's raw return combines maintained team heat, incremental heat added by the team, the drone's share of that gain and qualifying revisits. See [the reward definition](rl_interface.md#missions). Final heat points measure a single snapshot. Compare heat, coverage and failures on the same held-out maps when changing reward weights or episode caps.

## Run Diagnostics

`train_sb3.py` defaults to `--device auto`, which uses CUDA when PyTorch can see it. Use `--device cuda` to require CUDA or `--device cpu` to compare throughput. The device controls the PPO policy and updates, not the Godot simulation.

## Decision-Based PPO

On this Windows checkout, the launcher can run from any PowerShell starting directory:

```powershell
& "$env:USERPROFILE\Documents\GitHub\DroneSwarmGodotRL\training\Start-Patrol.ps1"
```

It uses the project venv and `Documents\godot.exe`, and launches the standard patrol map with rolling trajectories, shared Macro PPO, CUDA and 50,000 decisions. Simulated NFZ entry ends the shared episode and penalizes only the entering drone. Pass `-BlockNfz` to prevent entry. Common switches: `-Smoke` for a quick check, `-Render` to open the Godot window, `-Steps 100000` for a different budget, and `-Port 49189` if the default port is busy. `-GodotPath` and `-Device cpu` override the executable and device. The launcher leaves your working directory unchanged.

Team patrol defaults to `-HeatDecaySeconds 300 -EpisodeTicks 5400` (90 simulated seconds at repeat 1) and `-Gamma 0.997` per sync tick. Use `-HeatRewardWeight`, `-TeamGainRewardWeight`, `-DroneGainRewardWeight` and `-RevisitRewardWeight` to tune the reward components. Set both gain weights and the revisit weight to zero to isolate maintained heat. With `-ResumeFrom`, the launcher uses `-ResumeLearningRate 0.00005` by default, preserves the saved decision count and weights, and starts the new run's rolling episode statistics from scratch.

Launched trajectory training automatically selects Macro PPO. In other modes add `--macro_actions` to use the custom collector in `training/macro_ppo.py` with the usual SB3 PPO optimizer. Each world needs shared episodes and a positive episode cap. Train a fresh checkpoint or resume one from the same collector.

Use `--n_parallel 4` with `--godot_path` or `--env_path` to launch four independent worlds. Each uses the next port and seed starting at `--port` and `--seed`. The collector batches ready drones across worlds and handles their episode endings independently. Start with two worlds and compare decisions per second before increasing the count.

```powershell
& $python training\train_sb3.py --godot_path $godot --mission coverage --scenario forest --action_mode adjacent26 --macro_actions --n_parallel 2 --device cpu --timesteps 500000
```

The policy samples only for idle drones. A hold or rejected move lasts one sync tick. A started move lasts until that drone is ready again or a shared reset ends it. Each accepted trajectory decision moves one voxel. Other batch modes run the full execution batch per action. Rewards accumulate as `r0 + gamma*r1 + ...`. Continuation and GAE use `gamma^duration` and `(gamma*lambda)^duration` respectively, with both constants defined per sync tick.

Macro PPO targets `n_steps × total drone count` completed decisions per rollout, capped by the remaining training budget. It waits until all drones are ready before updating. At a mid-episode boundary the critic values the next observation for each drone, and collection resumes from that same state. At a time limit it uses each drone's final observation before reset. Failures and mission completion have zero continuation value. Advantages stop at each boundary, and the bootstrap affects training targets only. Episode CSV files record raw simulator rewards.

The learning rate uses the decision count at the start of the rollout. This keeps a single scheduled update from running at zero learning rate. If the last minibatch would contain one sample, the collector adjusts the batch size to keep advantage normalization active. Macro mode uses raw rewards and keeps the observation normalization selected by the preset outside trajectory mode.

`--timesteps` counts completed drone decisions in macro mode. The per-episode cap still counts sync ticks (each has `--action_repeat` physics ticks). Smaller repeats give timely decisions but generate more physics/bridge traffic. In `progress.csv`, compare `macro/sync_ticks`, `macro/decisions`, `macro/mean_duration_ticks`, and `macro/skipped_busy_samples`. The rolling policy scores only newly chosen directions. It conditions on both retained movements.

For trajectories, `actions/discrete_*_pct` counts all sampled directions, excluding retained steps. `actions/commit_*_pct` isolates newly proposed commitments, including proposals the planner rejected. `rollout/nfz_violation_pct` reports shared episode failures. The individual hit flags in the episode CSV identify which drones entered a zone.

The `[Environment]` line logs the actual mission and controller. A seven-action run must show `controller=discrete | actions MultiDiscrete([7])`. An experiment name does not select a controller.

- `parameters.txt`: launch options, effective world and PPO settings, versions, seed, and outcome.
- `swarm_episodes.csv`: one row per world episode, with reason, simulation time, raw mean drone return, coverage, final heat points and percent, mean heat and cold, and summed action outcomes. `patrol_team_heat_gain` sums new and restored heat; `patrol_drone_heat_gains` lists the shares in drone order. These are cumulative points, not the current snapshot. `policy_decisions` includes holds, busy commands and rejections. An abort or a failed later waypoint can follow a move that already started.
- `episodes.monitor.csv`: one row per drone per episode with its own rewards and action counts. Shared mission metrics repeat across drones.
- `progress.csv`, `log.txt`, and TensorBoard events: rollout and PPO statistics, including optimizer KL, learning rate, entropy and explained variance. The CSV and TensorBoard include action frequencies for discrete policies or the percentage of continuous action components clipped to the environment bounds. `train/clip_fraction` is a different metric: PPO probability-ratio clipping during optimization. The last row may contain only the final optimizer update.
- `godot.log`: engine warnings and errors when starting the local project with `--godot_path`. Use `--episode_log_every 10` to print every tenth episode, or `0` to keep episode summaries in CSV only.

`best_model.zip` is selected by sampled training return. Run `evaluate.py` without `--stochastic` for deterministic checkpoint selection. Then repeat with `--stochastic` and the same seeds to diagnose whether noise is doing most of the useful exploration. A large sampled-vs-deterministic gap is a warning, not a reason to compare the sampled policy against the deterministic one as if they were the same evaluation.

`--timesteps` sets the training budget in agent transitions (completed drone actions with macro PPO). PPO may round up to finish a rollout. `--max_episode_timesteps` caps shared sync ticks, including ticks while drones are in transit. The patrol launcher sets 5,400; the plain Godot default remains 1,200. Use `0` only with the tick-based trainer to disable that cap. Battery and other terminal conditions still apply.

## Tune The Planner

The default trajectory contains 20 face-adjacent movements. Three are committed and one is executed before each replan. See [the observation layout and training contract](rl_interface.md#rolling-trajectories). For a smaller first patrol experiment, try 6 predictions and 1 execution in the open scenario. Fewer predicted coordinates give PPO a smaller action space to explore.

```powershell
& $python training\train_sb3.py --godot_path $godot --mission patrol --scenario open --cone_length_voxels 5 --mpc_prediction_horizon 6 --mpc_execution_steps 1
```

Set both counts on the swarm scene root for editor runs. Training and evaluation accept the same flags. Keep the prediction horizon fixed when resuming or evaluating a checkpoint, since it sets the input and output sizes. Use the same execution count and cone depth for a comparable evaluation.

## Verify A Checkpoint

New runs include `contract.json` and `checkpoint_index.json`. Use the [benchmark protocol](benchmark_protocol.md) for matched trials and checkpoint selection. Older unversioned checkpoints require `-LegacyContract` for replay.

Paste these commands from any PowerShell directory. Replace the run name with the folder name printed when training started:

```powershell
$test = "$env:USERPROFILE\Documents\GitHub\DroneSwarmGodotRL\training\Test-Patrol.ps1"
& $test -Run RUN_NAME -CompareRandom
& $test -Run RUN_NAME -Render
```

The launcher reads the effective Godot settings from the training record, including scenario, action mode, macro readiness, prediction horizon, sensor geometry, episode cap, reward weights and NFZ mode. Old records without gain bonuses replay with those bonuses off. To compare a fine-tuned model with its source checkpoint under the new conditions, use the new run for `-Run` and pass both the new checkpoint and the full path to the older checkpoint in `-Checkpoints`. Headless defaults to one episode each on seeds 101, 202, 303, 404 and 505; rendered mode defaults to one episode on seed 101. Add `-Scenarios standard,cluttered` for separate standard and harder map results, `-CompareIdle` for a stationary reference, or `-Stochastic` for a separate sampled-policy evaluation. Open maps have no hazards; cluttered maps request six obstacles and three NFZs. Close training first or pass a different `-Port`.

With no `-Checkpoints`, the launcher uses `final_model.zip`, `interrupted_model.zip`, or `best_model.zip`, in that order. Pass `-Checkpoints interrupted_model.zip,best_model.zip` to compare the last saved policy of a stopped run with its training-return best. For a completed run, substitute `final_model.zip` for `interrupted_model.zip`.

Each evaluation saves `summary.txt` (aggregate by checkpoint and scenario), `episodes.csv` (one row per episode), `results.txt` (effective settings, trials and paired baseline differences) and `parameters.txt` under `training/runs/evaluation/<run>/`. For patrol, compare mean heat over the episode, mean cold percentage, and how often the swarm reached the time limit vs. failed early. Keep the episode cap, NFZ mode, and seeds fixed. Check per-seed improvements and compare an early checkpoint as well as random: beating random alone does not establish that the policy improved during training. For coverage, compare coverage and episode outcomes instead. A run with NFZ blocking cannot demonstrate learned avoidance from entry penalties. `-NfzMode penalize` can test unblocked behavior in Godot; report it as a different evaluation condition.

For a stronger result, use separate seed lists for checkpoint selection and final reporting, and keep the final list untouched while tuning. A scripted patrol is a stronger practical reference than idle or random.

## Other Launch Modes

- In the editor, choose **GridManager → Mission** and **Sync → Max Episode Timesteps** on the swarm scene. Leave **Use AirSim Bridge** off on the launch scene, start the trainer with both executable flags omitted, then press Play.
- For parallel worlds, export a fresh build and use `--env_path` with `--n_parallel`. Keep the executable and PCK together. Use a path without spaces for exported builds launched through the Godot RL Python wrapper.
- For a regression check, run `python training/check_env.py --godot_path PATH_TO_GODOT`. It checks coverage accounting, patrol sensor geometry, decay, reheating, and reset behavior.
# Coverage timing rewards

Forest coverage training defaults to a time cost of `0.00005 × elapsed sync ticks` on each tick, including movement and waiting. On success each drone receives the existing completion bonus plus `2000 × max(0, 1 − elapsed / limit)²`. The limit is the configured maximum episode timesteps. The quadratic cost accumulates to `−0.00005 × T × (T+1) / 2` after T ticks. These rewards apply to coverage only.

Override the defaults with `Start-ForestCoverage.ps1 -CoverageTimeCoefficient 0.00005 -CoverageSpeedBonus 2000`. Set either value to zero to disable that component. Existing runs retain their original training behavior until restarted.

Macro PPO closes each drone's rollout at its own decision boundary. After reaching the rollout target it waits up to 256 sync ticks for pending actions, discarding unfinished actions at the cap and bootstrapping from their starting values. Actions taken by already-closed streams during the drain are excluded from training.


### Adjacent26 safety

Use `-AdjacentSafety shadow` on `Start-ForestCoverage.ps1` to observe joint conflicts. Use `-AdjacentSafety enforce` to change execution dynamics. Resume requires the same safety mode as the checkpoint. For frozen cross-mode evaluation use `Test-ForestCoverage.ps1 -AdjacentSafety enforce` with an explicit run and checkpoint. The Python evaluator also supports `--joint_trace_limit` and `--policy_seed`. See the [benchmark protocol](benchmark_protocol.md#adjacent26-coverage-diagnostics).

The adjacent26 coordinator now carries decoded requests through arbitration to dispatch. The bounded trace uses numeric paths and records the selected action and applicable denial causes. Denial cause counts can overlap. Box-only predictions and received bumper callbacks are reported separately because they represent different events.


## Coordinated coverage training

Use `Start-ForestCoverage.ps1` with `-AdjacentSafety enforce -CoordinatedFrontiers
-IndividualDiscoveryFraction 0.4 -ExperimentName forest_coordinated` to train a
fresh policy. Keep the existing checkpoint for paired evaluation. The launcher
uses the usual forest defaults unless overridden.

Frontier coordination greedily assigns separate boundary cells to drones and
puts each assigned target first in its existing frontier observation. Targets
are recomputed per physics frame. The assignment uses Euclidean distance and
a three-cell separation, so a drone can lack an assignment when few frontiers
remain. Individual discovery credit splits overlapping new sensor discoveries
equally among observers. A fraction of 0.4 mixes 60% shared credit with 40%
individual credit, scaled by swarm size to preserve aggregate reward.
Joint safety enforcement uses the existing adjacent26 swept-volume coordinator.
These options change training behavior and are recorded in the checkpoint
contract. Start a new run for this configuration and evaluate against the
unchanged baseline on matched held-out seeds. Safety enforcement does not
guarantee zero collisions in deployment.
