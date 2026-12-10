# AirSim Swarm Mirror

The bridge is off in the main Godot scene unless you opt in. Godot is the source of truth for flight, safety checks, rewards and resets. The bridge sends each drone's name, pose, yaw and latest active waypoint on one WebSocket connection. AirSim spawns a named SimpleFlight mirror for every Godot drone and moves it to the same simulated pose. This is a visual and sensor integration, not independent AirSim flight control or PX4 control.

Start with the stand-alone test scene. It makes no RL connections and works before your mapper is running. It uses solid orange occupied leaves and smaller translucent teal free leaves. Unknown space is not rendered. **Free voxels** toggles the free layer. Press **M** or **Survey routes** to fly longer loops. In the shared arena, the demo separates the routes by sector and altitude and gives the drones different initial headings.

## 1. Start AirSim And The Bridge In WSL

Keep Godot in Windows. Use two `Ubuntu-24.04` WSL terminals. The commands below use the existing AirSim and ROS Jazzy install on this computer.

In the first Ubuntu terminal, start AirSim with the supplied mirror settings. This does not replace your normal settings file:

```bash
repo=/mnt/c/Users/Administrator/Documents/GitHub/DroneSwarmGodotRL
bash "$repo/tools/airsim/start_airsim.sh"
```

The launcher reduces Unreal's render quality to keep the overview and depth cameras usable on WSL's CPU Vulkan renderer (`llvmpipe`). It keeps the AirSim window visible and does not change global settings. Override the AirSim install directory with `AIRSIM_NH_DIR` if needed.

In the second Ubuntu terminal, start the v2 bridge. Stop the old `octomap_bridge_server.py` first if it already owns port 9080:

```bash
repo=/mnt/c/Users/Administrator/Documents/GitHub/DroneSwarmGodotRL
source /opt/ros/jazzy/setup.bash
source ~/obstacle-detection-sim/ros2_ws/install/setup.bash
~/obstacle-detection-sim/.venv/bin/python "$repo/tools/airsim/swarm_bridge.py"
```

Add `--without-map` for a drone-only check. The installed venv has `airsim`, `websockets` (14 or newer), `pyoctomap` and the sourced ROS message packages. AirSim uses RPC port 41451; Godot connects to `ws://127.0.0.1:9080` via WSL localhost forwarding. Keep the WebSocket listener local. Do not expose it on a public interface.

## 2. Open The Test Or Main Scene In Windows

From any PowerShell directory:

```powershell
$project = "$env:USERPROFILE\Documents\GitHub\DroneSwarmGodotRL"
$godot = "$env:USERPROFILE\Documents\godot.exe"

# Start here. Press M after the HUD shows AirSim | 8 drones.
& $godot --path $project -- --airsim_demo --airsim_drones=8

# Close the test scene before using the main scene.
& $godot --path $project -- --airsim_bridge
```

The main scene uses the **Swarm Controller**'s **Num Drones** setting. You can also enable **Use AirSim Bridge** on the main scene root in the Godot inspector. With no flag and the inspector option off, Godot does not open a bridge connection. For rendered training or replay, add `-Render -AirSim` to `Start-Patrol.ps1` or `Test-Patrol.ps1`. The bridge does not change policy observations or feed map occupancy into the planner. Pass `--airsim_url=ws://127.0.0.1:PORT` to Godot or `-AirSimUrl` to the launchers to use a different local port.

Both scenes use one active connection at a time. AirSim mirrors are named `Godot_Drone_0`, `Godot_Drone_1`, etc. Godot `(east, up, south)` aligns with AirSim `(north, east, down)` as `(-south, east, -up)` in wire coordinates. The default origin is AirSim's world origin; to move the entire Godot volume to another spot in the same Unreal level, pass `--origin NORTH EAST DOWN` (meters) to the server and adjust the overview camera in the settings if needed. The bridge does not reproduce Unreal buildings in Godot or move obstacles between the simulators.

The bridge accepts up to 256 named drones. The actual usable count and update rate depend on the AirSim level and machine. AirSim does not offer a public removal API for these vehicles, so the bridge parks removed mirrors and reuses their original IDs. Stop and restart AirSim together with the bridge server if you need to clear those vehicles.

## Shared Arena

Use the shared arena to compare the same geometry in both simulators. Both read `scenes/airsim/shared_arena.json`, which defines a 30-meter floor and four fixed box obstacles. The main Godot scene uses those boxes for collision and voxel occupancy, without adding random obstacles or NFZs in this mode. The normal map remains the default. In AirSim the arena is placed above the neighborhood; the city backdrop is not imported into Godot. Live depth mapping limits returns to the arena so the backdrop does not fill the Godot map.

1. Restart AirSim using `bash "$repo/tools/airsim/start_airsim.sh" --shared-arena` so its camera frames the raised arena.
2. In your separate Ubuntu bridge terminal, run:

   ```bash
   repo=/mnt/c/Users/Administrator/Documents/GitHub/DroneSwarmGodotRL
   ~/obstacle-detection-sim/.venv/bin/python -u "$repo/tools/airsim/swarm_bridge.py" --shared-arena --live-map
   ```

3. In Windows Command Prompt, run:

   ```cmd
   "C:\Users\Administrator\Documents\godot.exe" --path "C:\Users\Administrator\Documents\GitHub\DroneSwarmGodotRL" -- --airsim_demo --airsim_drones=8 --airsim_shared_arena
   ```

   For the main scene, replace `--airsim_demo --airsim_drones=8` with `--airsim_bridge`, keeping `--airsim_shared_arena`.

The bridge checks that Godot loaded the same manifest, then checks the position and scale it applied to each AirSim box. AirSim must expose a spawnable one-meter cube (the bridge looks for `Cube` or `SM_Cube`). Use `--arena-asset ASSET_NAME` and `--arena-cube-size METERS` for a different cube mesh. This matches the obstacle geometry, but AirSim is still a visual mirror rather than a second independent flight controller. See [AirSim's object-spawning API](https://microsoft.github.io/AirSim/api_docs/html/index.html).

## 3. Add OctoMap

### Live map from AirSim

Use the following command **instead of** the bridge command in step 1. You do not need ROS or a separate map publisher in this mode. Stop the synthetic map publisher if you previously used it. If the bridge has already created drones, restart AirSim together with the bridge before running this command.

```bash
repo=/mnt/c/Users/Administrator/Documents/GitHub/DroneSwarmGodotRL
~/obstacle-detection-sim/.venv/bin/python -u "$repo/tools/airsim/swarm_bridge.py" --live-map
```

Open the bridge test scene in Godot (step 2). The map starts empty. After the first depth scans, the bridge prints `Live OctoMap #1` and the occupied/free HUD counts increase. Press **M** to see it grow as the drones move. The bridge takes turns reading the mirrored drones' front depth cameras. It adds occupied evidence at measured surfaces and free evidence along the intervening sightlines. Out-of-range and missing readings stay unknown. Both the test and the main scene receive this same shared map.

The defaults are 0.75-meter voxels, a 35-meter range and a target of four scans per second shared across the swarm. The actual rate depends on how quickly the renderer returns each image. The supplied simulator settings use 160 x 90 depth frames with the bridge sampling every fourth pixel in both directions. The depth RPC timeout defaults to 20 seconds independently of pose updates; adjust with `--map-timeout`. Use `--map-resolution`, `--map-range`, `--map-hz` and `--map-stride` to adjust detail and cost. The map accumulates while the bridge runs and clears when the bridge restarts. It is an AirSim visualization; it does not change Godot's collisions or flight decisions. See [AirSim's depth image API](https://microsoft.github.io/AirSim/image_apis/).

**Verify the live map.** With Godot connected, the bridge prints `OctoMap ... cameras` every 10 seconds by default. Each drone has a cumulative `fused/attempted` count plus `no hits` (the camera returned a frame but no usable depth points) and `errors` (capture or processing failed). Look for all active drones to contribute while facing geometry in range. `--map-report-interval 5` reports more often; `--map-report-json ./octomap_report.json` writes the latest snapshot to that path.

With `--shared-arena`, the bridge also audits the entire uncapped map against the manifest. Each box reports `false-free/boundary-free/surface-occupied` counts. A false-free leaf is a teal leaf with a center deeper than one finest voxel from every face, also requiring the full leaf to fit inside the box. Boundary-free leaves have centers just inside a face and aren't counted as confirmed errors. Surface-occupied leaves show that the mapper saw parts of the box; zero false-free leaves do not prove accuracy where the camera has not mapped anything. The JSON includes example false-free coordinates in bridge-local NED. The audit never edits the live map.

### Map from ROS

Without `--live-map`, the server subscribes to your existing mapper's `/octo_full` by default. It broadcasts both occupied and known-free leaves, with each leaf's actual size. It also picks up changes when a map's leaf count stays the same. Without a running ROS map producer, drone mirroring still works but the map stays empty.

For multiple maps, repeat `--octomap-topic` with a distinct ID for each world-aligned topic, for example `--octomap-topic 0=/octo_full --octomap-topic 1=/drone_0/octomap --octomap-topic 2=/drone_1/octomap`. Binary ROS OctoMaps must be in a shared north/east/up `map` or `world` frame. The bridge does not create per-drone maps from one source or transform local maps through TF. Each stream has its own layer. An oversized stream is capped at 50,000 leaves by default, keeping occupied leaves first.

For a synthetic ROS check, start the bridge with `--octomap-topic 0=/godot_bridge_test_map`. In another sourced Ubuntu terminal run `publish_test_map.py --topic /godot_bridge_test_map` with the same venv. The Godot test scene should show one occupied and one free voxel. To test the Godot side without AirSim or ROS, start the server with `--mock`; the HUD identifies mock mode.

AirSim reference: [runtime vehicle creation](https://microsoft.github.io/AirSim/multi_vehicle/) and [ExternalPhysicsEngine settings](https://microsoft.github.io/AirSim/settings/).
