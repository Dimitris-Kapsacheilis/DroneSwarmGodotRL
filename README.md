# Drone Swarm RL

Choose the dense forest environment in Godot or from the training CLI. See [Training maps](docs/training_maps.md) for setup and commands.

Train three simulated drones in a shared 3D voxel grid with Godot 4.3, Godot RL Agents, and Stable-Baselines3 PPO. The drones share a policy while each controller observes and acts from its own position.

| Mission | Objective | Default sensor |
| --- | --- | --- |
| `coverage` | Discover new free voxels and reach the coverage target | Legacy spherical footprint |
| `patrol` | Keep free voxels warm by revisiting them as their heat fades | Forward cone aimed along travel |

The explicit `box`, `cone`, and `legacy` sensors work with either mission. With `auto`, the mission chooses its default. Select the mission and sensor on **GridManager** in Godot or set them when launching the trainer.
The cone extends five voxels forward by default. Change **Cone Length Voxels** on **GridManager**. Set **MPC Prediction Horizon** and **MPC Execution Steps** under **Trajectory MPC** on the root of `scenes/swarm_test.tscn`.

Coverage shows the total coverage percentage and builds up each drone's voxel trail on revisits. Patrol shows the current heat percentage and the heat score, the sum of heat across voxels. Its shared voxel trail fades as the underlying heat decays.

The default [trajectory policy](docs/rl_interface.md#rolling-trajectories) predicts 20 adjacent voxels with a GRU, commits three and executes one before replanning. Teammates observe the latest published plan. Start a fresh checkpoint for this action space.

For a single choice among the 26 neighboring voxels and hold, train with `--action_mode adjacent26`. See the [RL interface](docs/rl_interface.md#action-modes) for the action indices and availability checks.

## Moving wildlife

Enable low-poly birds, tree-climbing squirrels and ground-moving deer with `--moving-obstacles` after Godot's `--` separator. Add `--map=forest` to use the forest map. In the editor, enable **Moving Wildlife → Moving Wildlife** on the Obstacles node and adjust species counts. Training and evaluation launchers accept `-MovingObstacles`. See [moving wildlife](docs/moving_wildlife.md) for behavior and limitations.

## Swarm Sandbox

Open `scenes/sandbox.tscn` in Godot and press **F6**, or launch it from the project directory:

```powershell
& $godot --path . -- --sandbox
```

It starts with one idle drone and an empty map. Use the **Sensor** tab to tune the cone and scan once or continuously, **Flight** to switch cameras or movement, and **Scene** to change drone, obstacle and NFZ counts. See [sandbox controls and connections](docs/sandbox.md) for the keyboard and bridge workflow. The normal training scene remains the default.

## AirSim Bridge

The main swarm runs locally by default. Use `--airsim_demo` to open the bridge test scene, or `--airsim_bridge` to mirror the main swarm into AirSim. Both use the same named multi-drone WebSocket bridge.

```powershell
& "C:\path\to\godot.exe" --path . -- --airsim_demo --airsim_drones=8
```

See the [Windows and WSL setup](docs/airsim_bridge.md) for running AirSim, mirroring the swarm, displaying occupied and free OctoMap leaves, and connecting a rendered PPO run.

## Quick Start

Open `project.godot` in Godot 4.3 once to import assets. Then from the repository root in PowerShell:

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r training\requirements.txt
$godot = "C:\path\to\godot.exe"
& .\training\Start-Patrol.ps1 -GodotPath $godot -Device cpu -Smoke
```

This runs a short PPO smoke test. Remove `-Smoke` for a full training session and add `-Render` to watch it. Every run creates a dated folder under `training/runs/` containing `parameters.txt`, episode metrics, TensorBoard logs, and saved checkpoints.

## Where Things Live

| Folder | Contents |
| --- | --- |
| `scenes/` | Main simulation, sandbox, drone and obstacle prefabs, and optional AirSim viewer |
| `scripts/` | Simulator, navigation, grid, and per-drone RL controllers |
| `scripts/missions/` | Patrol heat state and scoring |
| `addons/godot_rl_agents/` | Included Godot-to-Python bridge |
| `training/` | Training, evaluation, and test launchers |
| `scripts/legacy/`, `training/legacy/` | Archived controller and discrete-action experiments |
| `exports/` | New Godot builds, kept out of Git |
| `docs/` | [Project layout](docs/project_layout.md), training workflow, and environment contracts |

Start with [Verify a Checkpoint](docs/training_setup.md#verify-a-checkpoint) to replay a checkpoint or compare it against earlier checkpoints and random or idle baselines. See the [RL interface](docs/rl_interface.md) for mission behavior, sensor geometry, and episode limits. The older masked PPO experiments require discrete actions.

Run `training/Test-Project.ps1` to check a change; add `-Render` to verify the patrol trail and sandbox. Git LFS is needed for tracked binary assets. Export a fresh build into `exports/` before using a packaged executable.

See the [benchmark protocol](docs/benchmark_protocol.md) for versioned checkpoint records, matched selection trials and final evaluation.

See [route missions](docs/route_missions.md) for following and formation settings and replay.

### Joint safety options

Forest coverage training and evaluation accept `-AdjacentSafety legacy|shadow|enforce`. The default is legacy. See the [RL interface](docs/rl_interface.md#adjacent26-joint-safety) for transition semantics and the [benchmark protocol](docs/benchmark_protocol.md#adjacent26-coverage-diagnostics) for serial frozen-policy evaluation.


The enforced adjacent26 contact check uses synchronized bumper geometry before terminal capture. See [the RL interface](docs/rl_interface.md#teammate-contact-and-callback-timing) for callback handling and checkpoint compatibility.

## Domain randomization

Forest training supports opt-in domain randomization with configurable clean episodes. See the [training guide and limitations](docs/domain_randomization.md).

See [domain sensitivity](docs/domain_sensitivity.md) for paired sweeps, [exploratory results](docs/domain_sensitivity_results.md) for the two-checkpoint comparison, [age observations](docs/age_comparison.md) for the input comparison and [empirical fitting](docs/empirical_profile_fitting.md) for measured parameter traces.
