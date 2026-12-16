# RL Interface

## Rolling trajectories

Three drones share one actor and critic. Each drone has its own observation, commitment queue, reward and decision history. The patrol launcher uses Macro PPO with a 20-voxel plan, three committed moves and one move per decision. Start a fresh model for this interface. Absolute-coordinate checkpoints and the feed-forward ONNX exporter are incompatible.

1. The actor proposes 20 face-adjacent steps. Each token selects +X, -X, +Y, -Y, +Z or -Z in that order. The wire format uses 20 discrete fields named `step_00` through `step_19`. The actor excludes moves outside the grid.
2. Godot checks the three committed segments against the grid and predicted dynamic clearance, publishes the full accepted proposal and sends just the first destination to the Navigator. The other 17 points express intent and carry no guarantee of future clearance.
3. On arrival the two outstanding commitments become the next plan's fixed prefix. The policy reads those choices, generates a new third commitment and regenerates the 17 tentative steps. Godot enforces the retained prefix even if a client tries to overwrite it. A rejected extension leaves safe commitments in place for another attempt. An unsafe retained segment or safety abort withdraws the plan.
4. Observations refresh every sync tick. Simultaneous decisions see the previous publication. Each teammate sees all 20 points of the latest accepted proposal in its next observation, including the just-reached point when the move finished within one tick. Reset clears the plans.

The actor uses an observation MLP and a 128-unit GRU to decode successive directions. The GRU starts fresh for each proposal. PPO replays the sampled sequence with teacher forcing and sums conditional log probabilities over free steps only. Entropy is averaged over free steps. The collector accumulates rewards until the next decision or shared termination, and estimates advantages separately for each drone. The actor and critic use raw simulator features so exact direction tokens, boundary distances and commitment flags survive unchanged.

### Default trajectory observation

| Zero-based indices | Data |
| --- | --- |
| 0–94 | State, mission, hazards, teammates and seven directional samples at one-voxel spacing |
| 95–334 | Three teammate slots with 20 relative XYZ positions and a status per point, in the same nearest-first order as teammate state |
| 335–341 | Busy, active target offset and sensor heading |
| 342–353 | Free-space indicator and mission interest for each neighbor of the last retained commitment, or the current cell at reset |
| 354–359 | Room along each signed axis, capped at the horizon and divided by it |
| 360–439 | Own remaining plan as XYZ unit directions and status, padded to the horizon |

Status is 1 for committed, −1 for tentative, 0 for padding and 0.5 for a teammate's just-reached first point. Empty plan slots are zero. With default tracking limits the size is 120 + 16 × horizon. Different horizons require matching checkpoints.

The boundary distances and own direction tokens share the same starting voxel. During a slow move, that anchor stays at the start of the active edge until the drone reaches the next center. This keeps the direction valid after the drone crosses the voxel face. Teammate plan coordinates saturate at the observation range of −1 to 1.

A newly accepted trajectory incurs a small cost once per decision. The controller multiplies the fraction of tentative steps that enter blocked cells or immediately reverse by `trajectory_plan_cost_weight` (default 0.01). Actual scans and movement determine mission rewards. Tentative points do not earn coverage or heat.

## Action Modes

- `trajectory` (default) uses the rolling procedure above. `--mpc_prediction_horizon` sets plan length and `--mpc_execution_steps` sets the number of committed moves, capped at plan length. Replanning always follows one completed voxel.
- `local_step` accepts one three-value action in `[-1, 1]`. Each component is scaled to two voxels and rounded to a grid offset from the current cell. Zero means hold. The mode uses one waypoint regardless of the older MPC flags. It adds seven observation values: busy state, active target offset, and the sensor heading (including the heading retained while stopped). The default observation size is 111. Start with `--action_repeat 4`, and use the same action mode and repeat in evaluation.
- `discrete` chooses one of seven commands: `+X`, `-X`, `+Y`, `-Y`, `+Z`, `-Z`, or hold, in that order. Each move requests one octree step (three voxels by default), matching the directional observation slots. It uses the same 111-value observation layout as `local_step` and ignores the MPC waypoint counts. Start with `--action_repeat 4` and use the same mode for training and evaluation. Train a fresh checkpoint for this mode.
- `bounded_routes` chooses one of 19 routes: the six axis directions, hold (index 6), and twelve face diagonals. It builds the configured waypoint horizon from the drone's current voxel, taking up to two voxels per axis per waypoint and reflecting inward at world boundaries. The observations include each choice's first offset. The policy samples only one route index, so the part beyond the execution prefix has no separate action outputs. Boundary validity is guaranteed by construction; NFZ, obstacle and teammate checks are unchanged and can still reject or abort a move. This is not an obstacle action mask. Start a fresh model and use the same action mode, horizon and repeat for evaluation.

All modes reject blocked or unsafe moves; the simulator does not silently substitute a different destination. The observation includes vectors to the closest NFZ bounds, relative positions and velocities for obstacles and teammates, and directional static and dynamic clearance. The dynamic slots report signed margins against the planner's clearance threshold at observation time. They are inputs to PPO, not a hard action mask. Distinguish ignored busy commands (`busy_action_pct`), commands decoded as holds (`hold_action_pct`), moves that started (`started_move_pct`), static and dynamic rejections, and `safety_aborts` after movement started. The last three counts are per drone per episode. A previously accepted segment can become unsafe before the next decision.

## Grid and navigation

The grid origin is the world origin. Cell (x, y, z) has its center at (x + 0.5, y + 0.5, z + 0.5) times the cell size. The Navigator finishes a movement when it reaches the center. Each physics tick advances at most one path cell. A map change that blocks the current edge cancels navigation and withdraws the published plan.

The planner checks each hazard against its own clearance requirement. A teammate's closing speed increases the required separation from that teammate alone. The directional observation reports the smallest relative margin across the hazards. Predictions for later commitments include the wait until the next decision tick. Training spawns also respect clearance from obstacle centers, which can change starting positions for existing seeds.

Direct routes use the same corner checks in either direction. A diagonal requires all intermediate face and edge neighbors to be free. Only the separate batch navigation API uses 18-connected A* detours. It returns an empty route for a blocked or unreachable goal.

A box or sphere blocks cells where its volume overlaps the voxel interior. Touching a voxel face alone does not count. The grid uses conservative world-axis bounds for rotated boxes and the largest scale factor for nonuniformly scaled spheres. A no-fly zone includes cells whose centers fall inside its polygon and altitude range.

Coverage frontiers are free, unvisited cells next to a visited cell along a face. Each drone receives the nearest candidates to its position. Patrol continues to use sampled cold cells. These changes can affect free-cell counts and evaluation scores even with identical map seeds. Compare checkpoints on the same simulator revision.

## Missions

- **Coverage** credits each drone for the team's new free voxels on the sync tick of the scan, including during flight, after a rejection and on completion. Rejection penalties and the completion bonus apply separately. Movement shaping measures progress toward the frontier observed when the action began, even if the scan has since moved the frontier.
- **Patrol** rewards the time integral of team mean heat (default weight 150), new or restored team heat (200), the drone's share of that gain (450) and qualifying team revisits (300). The gain and revisit terms divide by the number of free voxels. A voxel gains only the increase over its current heat from the strongest reading. The strongest drone receives credit, with ties split equally. A revisit counts once per voxel after a gap of at least 12 seconds between readings of strength 0.2 or higher. Set the revisit weight to zero to disable this bonus. Invalid-move and abort penalties remain per drone.

The cone faces along the current navigation segment and widens over its five-voxel default depth. Its depth and field of view are configurable. An idle drone retains its last heading and starts facing Godot's forward axis after reset. The legacy sphere uses the sensor radius as its maximum range, and the axis-aligned box uses it as its half-width. Heat is strongest close to the drone and falls off with forward and lateral distance. Grid boundaries clip the footprint, and blocked cells stay excluded.

On **GridManager**, **Heat Decay Seconds** sets the lifetime of a fully heated voxel. It defaults to 300 simulated seconds. **Heat Distance Falloff** scales how much heat each sensor reading deposits. Set it to 0 for uniform readings, 1 for the standard falloff, or above 1 for a steeper drop with distance. Cells that start with partial heat cool sooner. Training and evaluation expose these settings as `--heat_decay_seconds` and `--heat_distance_falloff`.

## Episodes

Collision and battery depletion events end the shared episode. Only drones with the corresponding individual failure flag receive the terminal penalty. Obstacle collisions default to −200 and teammate collisions to −180 for each participating drone. Only drones entering an NFZ receive the −25 NFZ penalty. Evaluation reports whether any drone entered. Earlier checkpoints may have been trained with shared collision and battery penalties.

The generic trainer defaults to `--nfz_training block`: Godot rejects moves through no-fly zones. The patrol launcher selects penalized entry by default. Pass `-BlockNfz` to block entry. Use `--nfz_training penalize` to let a simulated drone attempt those routes. The first detected entry stops that drone and ends the shared episode with the NFZ penalty. Zone observations, spawn restrictions and heat scoring are unchanged. Static obstacles, teammates, and world bounds remain protected by the existing checks. Use the same flag in evaluation to measure learned avoidance rather than the protection supplied by the NFZ route filter.

The bridge captures each agent's terminal observation and metrics before resetting the shared world once. The observation returned with `done` starts the next episode. The shared sync-tick cap sends `TimeLimit.truncated` so both PPO collectors can bootstrap from the terminal observation. The accepted-path cap counts a move once when its first segment starts. Holds, rejections before dispatch and busy commands leave that count unchanged. Reaching the accepted-path cap, battery depletion, safety failures and coverage success are true terminals with zero continuation value.

Patrol metrics report current mean heat and the time-weighted mean over the episode. Coverage percentage remains available in patrol as a secondary diagnostic. Headless runs omit trail rendering. Visible runs sample the simulation independently of the slower trail rebuilds.

The HUD's patrol heat percentage is total current heat divided by the traversable voxel count. The heat score is the same total before normalization. One fully heated voxel contributes one point. The rendered trail uses that same voxel heat for color and opacity, and fades in simulated time between mesh uploads.

Patrol's local mission observations use live heat, so a cooled voxel becomes a candidate for another visit. Coverage keeps the visited-state semantics. Directional observations mark out-of-grid samples blocked and use the planner's straight-path check. Drone and teammate velocity observations use Navigator movement for the kinematic drone bodies. The observation dimensions are unchanged, but these features differ from observations used to train earlier checkpoints.
