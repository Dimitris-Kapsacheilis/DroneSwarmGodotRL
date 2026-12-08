# Swarm Sandbox

Open `scenes/sandbox.tscn` and press **F6** in Godot, or pass `--sandbox` after `--` when launching the project. Nothing connects automatically. The sandbox uses the same grid, sensor model, drone prefab and route safety checks as the training scene.

## Inspect the Sensor

The initial view is one idle drone with live patrol heat. On **Sensor**, choose the shape, cone depth, FOV, radius, decay and distance falloff. Changing sensor parameters clears old heat so it cannot be mistaken for the new footprint. For a single exposure, turn off **Live scanning**, click **Clear trail**, then click **Scan once**. Cooling continues while live scanning is off. **Scan selected drone only** isolates the drone picked on the **Flight** tab.

## Move and Edit

On **Flight**, choose **Idle**, **Keyboard**, or **Random**. Keyboard mode moves the selected drone with `W`/`A`/`S`/`D` and changes altitude with `Q`/`E`. The heading control rotates the sensor while stationary. Speed controls Navigator flight speed. The Close, Top, Side, and Map cameras and distance control change only the view.

On **Scene**, set drone, obstacle, and NFZ counts. Count or seed changes rebuild the layout and clear trail history. Reusing the same seed and counts gives the same layout. **Reset layout** also recovers from a collision during manual or random flight.

## Connect PPO

On **RL**, set the action mode, action repeat, and TCP port. Start Python without `--godot_path` or `--env_path` so it waits for this scene rather than launching a separate world:

```powershell
& $python training\train_sb3.py --port 11008 --experiment_name sandbox_test --n_steps 32 --timesteps 1024
```

Then turn on **RL trainer** in the header. The sandbox rebuilds a clean episode and sends its current drone roster and spaces to PPO. World and controller settings lock until you disconnect, but inspection cameras still work. Stop Python with Ctrl+C to save its checkpoint before changing settings. The sandbox stays open after Python disconnects. Use the separate standard scene for comparable benchmark runs.

## Connect AirSim Map

Turn on **AirSim** to listen for the existing simulated OctoMap stream on UDP `5005` (editable on the **RL** tab). The map opens in a separate view, and the sandbox's local simulation pauses until you turn the toggle off. The status shows whether a complete map arrived. This is a read-only inspection connection; the sandbox does not send flight commands. The separate AirSim demo scene remains available through the existing launcher option.
