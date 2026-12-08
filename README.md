# Drone Swarm RL

Train three simulated drones in a shared 3D voxel grid with Godot 4.3, Godot RL Agents, and Stable-Baselines3 PPO. The drones share a policy while each controller observes and acts from its own position.

| Mission | Objective | Default sensor |
| --- | --- | --- |
| `coverage` | Discover new free voxels and reach the coverage target | Legacy spherical footprint |
| `patrol` | Keep free voxels warm by revisiting them as their heat fades | Forward cone aimed along travel |

The explicit `box`, `cone`, and `legacy` sensors work with either mission. With `auto`, the mission chooses its default. Select the mission and sensor on **GridManager** in Godot or set them when launching the trainer.
The cone extends five voxels forward by default. Change **Cone Length Voxels** on **GridManager**. Set **MPC Prediction Horizon** and **MPC Execution Steps** under **Trajectory MPC** on the root of `scenes/swarm_test.tscn`.

Coverage shows the total coverage percentage and builds up each drone's voxel trail on revisits. Patrol shows the current heat percentage and the heat score, the sum of heat across voxels. Its shared voxel trail fades as the underlying heat decays.

## Swarm Sandbox

Open `scenes/sandbox.tscn` in Godot and press **F6**, or launch it from the project directory:

```powershell
& $godot --path . -- --sandbox
```

It starts with one idle drone and an empty map. Use the **Sensor** tab to tune the cone and scan once or continuously, **Flight** to switch cameras or movement, and **Scene** to change drone, obstacle and NFZ counts. See [sandbox controls and connections](docs/sandbox.md) for the keyboard and bridge workflow. The normal training scene remains the default.

## AirSim Bridge

The project starts the local swarm by default. To open the existing AirSim and OctoMap scene, enable **Use AirSim Bridge** on the root of `scenes/launch.tscn`, or launch Godot with the option below. Use `--airsim_bridge=false` to override the scene setting from the command line.

```powershell
& "C:\path\to\godot.exe" --path . -- --airsim_bridge
```

In AirSim mode, the OctoMap scene listens for map data on UDP port `5005` and connects to the external waypoint controller on loopback port `5006`. Press `M` to start the scene's waypoint sequence once the map and controller are ready. The current bridge is a one-vehicle viewer and waypoint demo. The PPO trainer and patrol HUD use the local Godot swarm scene.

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
