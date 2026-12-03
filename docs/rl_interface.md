# RL Interface

`scenes/swarm_test.tscn` hosts one shared episode with three per-drone AI controllers. Stable-Baselines3 treats the three controllers as vectorized agents and uses the same policy for each. Their transitions are correlated because they share one world. Use multiple exported processes for independently seeded worlds.

## Actions And Observations

- Each controller advertises `flight_waypoint`, a 60-value continuous action in `[-1, 1]`. The values encode 20 XYZ grid waypoints. The controller validates the proposed trajectory and the Navigator executes up to the configured batch size.
- Each controller returns a 275-value `obs` vector at the default scene settings. Features include pose, velocity, shared coverage, battery, frontiers, no-fly zones, obstacles, teammates, and trajectory context.
- Changes to waypoint horizon or feature counts can change the declared spaces and make existing checkpoints incompatible.

## Episode Lifecycle

- A step advances the configured number of physics ticks. An in-progress trajectory keeps control of the Navigator until its current batch ends.
- Grid coverage gives positive reward. Invalid moves, revisits, and safety events can reduce reward. Reaching the coverage target gives a completion bonus.
- Coverage success, collision, no-fly-zone entry, battery depletion, or the action limit can end the shared episode for all three agents.
- On termination, Sync captures terminal observations and metrics in `info` before rebuilding the shared world once. The observation returned with `done` is the starting state of the next episode.
- Seeded launches initialize the random streams used by zones, obstacle placement, drone placement, and optional observation noise. The first explicit reset uses these seeded streams.

Terminal metrics include coverage percentage, success, collision types, no-fly-zone entry, and battery depletion. The PPO trainer passes them to SB3's episode monitor.
