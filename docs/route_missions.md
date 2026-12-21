# Route missions

The simulation supports `following` and `formation` alongside coverage and patrol. Start a fresh checkpoint for each mission. Their observation schemas add 12 values after the busy/target/heading fields and before the trajectory neighbor samples.

## Following

The seeded beacon travels back and forth along a 10-cell traversable route at 1 world unit per simulated second. The policy receives relative position, velocity, visibility, last-seen age and validity. When the beacon is hidden, the last observation is retained with its age and zero velocity. Visibility uses the configured cone depth and field of view with grid line of sight.

Contact counts when at least one drone sees the beacon at a distance of 2–5 units. Team credit is capped at one second per simulated second. The mission succeeds after 30 seconds with at least 60% contact and no continuous loss exceeding 12 seconds. Reports include contact fraction, distance error, longest loss and mean reacquisition time.

## Formation

Each drone receives a stable slot relative to the moving frame. Slots are spaced by approximately three cells across the route. Observations include the desired offset, frame velocity and mean slot error of the three nearest peers. Slot error is penalized over simulated time, with an additional penalty for separation below one unit.

Success requires all slots within 0.75 units for three seconds and progress along at least 80% of the route. The window is 30 seconds. Reports include RMS and worst slot error, time in shape and minimum separation.

## Running

```powershell
& .\.venv\Scripts\python.exe training\train_sb3.py --godot_path $godot --device cpu `
    --mission formation --scenario standard --action_mode trajectory --macro_actions `
    --policy_arch graph --drone_count 3 --route_seed 901 --timesteps 50000
& .\.venv\Scripts\python.exe training\evaluate.py --match_run RUN_DIRECTORY `
    --godot_path $godot --model CHECKPOINT --compare_reference
```

The route seed is independent of the map seed. By default it is derived from the map seed using XOR with 104729. The draft manifests use this derivation. Route generation rejects infeasible layouts after 500 attempts. The observation-only reference follows the visible beacon or slot and uses the trajectory heuristic when contact is unavailable.

The route parameters are recorded in each run contract. The draft selection manifests and short integration checks do not establish learned performance. Full matched trials and reviewed final seed lists remain pending.
