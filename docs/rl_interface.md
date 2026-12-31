# RL Interface

Run settings expose a versioned observation schema and roster count. Terminal information includes the reset-time layout and start-state hashes. Training and evaluation validate the saved simulator contract before using a versioned checkpoint. See the [benchmark protocol](benchmark_protocol.md) for compatibility and legacy replay details.

## Rolling trajectories

### Optional graph observations

`graph_trajectory_v1` adds one presence bit per tracked peer immediately before the six boundary distances. Peer state and plan blocks retain their nearest-first ordering. Exact distance ties use drone IDs. The default `rolling_trajectory_v1` layout remains unchanged.

The graph extractor encodes each peer's eight state values and four values per waypoint with shared weights, averages valid messages and includes the valid count. Empty neighborhoods produce zero messages. The three-peer capacity gives partial observations for larger rosters. The raw decoder tail remains unchanged.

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
- `adjacent26` selects one of the 26 immediately neighboring voxels or hold using a single integer from 0 to 26. Each coordinate changes by at most one cell. Diagonal moves go directly to the adjacent center. No continuous action clipping or rounding is used. Index 6 means hold. The index order is 0–5 `+X, −X, +Y, −Y, +Z, −Z`, 7–18 the XY, XZ and YZ diagonals (signs `++, +−, −+, −−` within each pair), and 19–26 the XYZ corners (signs `+++, ++−, +−+, +−−, −++, −+−, −−+, −−−`).
- `adjacent26_v1` appends 27 availability bits to the navigation observation. Godot checks bounds, blocked cells and diagonal corner clearance. The PPO policy masks unavailable choices during sampling and scoring. Moving hazards are checked separately at execution and can still cause rejections or aborts. Observation normalization is disabled for this mode to preserve the bits. Use a fresh checkpoint. The default observation has 138 values. TensorBoard records `actions/adjacent_0_pct` through `actions/adjacent_26_pct` and `actions/adjacent_hold_pct`; episode logs retain the usual move and rejection metrics.
- `bounded_routes` chooses one of 19 routes: the six axis directions, hold (index 6), and twelve face diagonals. It builds the configured waypoint horizon from the drone's current voxel, taking up to two voxels per axis per waypoint and reflecting inward at world boundaries. The observations include each choice's first offset. The policy samples only one route index, so the part beyond the execution prefix has no separate action outputs. Boundary validity is guaranteed by construction; NFZ, obstacle and teammate checks are unchanged and can still reject or abort a move. This is not an obstacle action mask. Start a fresh model and use the same action mode, horizon and repeat for evaluation.

All modes reject blocked or unsafe moves; the simulator does not silently substitute a different destination. The observation includes vectors to the closest NFZ bounds, relative positions and velocities for obstacles and teammates, and directional static and dynamic clearance. The dynamic slots report signed margins against the planner's clearance threshold at observation time. They are inputs to PPO, not a hard action mask. Distinguish ignored busy commands (`busy_action_pct`), commands decoded as holds (`hold_action_pct`), moves that started (`started_move_pct`), static and dynamic rejections, and `safety_aborts` after movement started. The last three counts are per drone per episode. A previously accepted segment can become unsafe before the next decision.

## Grid and navigation

The grid origin is the world origin. Cell (x, y, z) has its center at (x + 0.5, y + 0.5, z + 0.5) times the cell size. The Navigator finishes a movement when it reaches the center. Each physics tick advances at most one path cell. A map change that blocks the current edge cancels navigation and withdraws the published plan.

The planner checks each hazard against its own clearance requirement. A teammate's closing speed increases the required separation from that teammate alone. The directional observation reports the smallest relative margin across the hazards. Predictions for later commitments include the wait until the next decision tick. Training spawns also respect clearance from obstacle centers, which can change starting positions for existing seeds.

The planner uses at least a 0.89-unit drone envelope. It adds a bounded allowance for measured obstacle acceleration and uses a declared enclosing radius for rotating obstacles. Active movement aborts forecast relative motion over up to one second. These checks do not guarantee collision avoidance. Estimated mode uses delivered occupancy without a moving-object tracker. Static voxel, corner, world-boundary and configured NFZ checks still apply.

The `_clearance_v6` observation schema uses a 20-unit-per-second scale for obstacle-relative velocity and closing speed, clipped to the observation bounds. Own and teammate velocity scales are unchanged. This improves the representation of ordinary moving obstacles while saturating larger speeds. Train a fresh checkpoint and compare results on the same simulator revision.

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

`SwarmController` checks drone pairs after movement and before Sync collects rewards. Sharing a voxel or passing within 0.65 world units during a tick triggers teammate collision handling, including crossing paths between tick endpoints. Both participants receive the collision penalty and the shared terminal transition uses the existing training reset. Reset clears the previous positions so respawning is not treated as movement.

### Adjacent26 joint safety

Local three-drone, unit-voxel coverage with macro actions, repeat 1 and the legacy radius-three sensor supports `--adjacent_safety legacy|shadow|enforce`. Legacy remains the default. Shadow evaluates joint proposals while executing the legacy requests. Enforce changes transition dynamics and may force waits. The 138-value observation, static availability bits, action indices and reward coefficients remain unchanged.

The coordinator checks all request/wait combinations against clamped Navigator travel, including residual travel and stationary arrivals. It checks same end voxels, swept centers below 0.65 and swept bumper–bumper and bumper–body boxes. World-aligned enabled box shapes are required in enforce mode. Boxes touching within 0.00001 world units count as overlapping. Continuous overlap can be stricter than engine callbacks. Existing collision monitoring remains active.

Valid denied requests age until served or replaced by a hold or invalid request. A forced wait consumes the decision interval and retains discovery and time accounting. It receives the existing stationary revisit shaping and does not receive the invalid-action penalty. PPO retains the sampled request and its original probability. A repeated conflict can deadlock until the policy requests a separating move. Coordinated stopping is checked before motion, and an unsafe stop terminates the trial as safety infeasible. This is a simulation safety mechanism with no general collision-free guarantee.

Safety mode and geometry version are recorded separately from the observation schema. Missing checkpoint metadata means legacy. Training resume requires matching dynamics. Frozen evaluation can explicitly select a different mode and records both modes.

### Teammate contact and callback timing

In enforced adjacent26, the swarm checks synchronized bumper–bumper and bumper–body paths after Navigator movement and before Sync collects rewards. A box contact terminates the episode even when centers remain in different voxels. This gives collision precedence over coverage success on that transition. The geometry is conservative and counts touching within 0.00001 units.

Godot's peer bumper callbacks remain connected. If a callback corresponds to a recent synchronized interval with no box contact, it is classified as a transient callback and counted as joint_ignored_transient_bumpers. Unknown or unsupported intervals fall back to the callback. Obstacle callbacks are unchanged. Reset clears the interval history and the counter. This behavior applies to enforce, while legacy and shadow retain their existing callback behavior.

The enforced contact semantics use geometry version adjacent_joint_boxes_v2. They change episode outcomes while leaving observations, actions and tick timing unchanged. Existing v1 enforced checkpoints require an explicit cross-mode frozen evaluation and cannot be resumed as v2 training without matching dynamics.

The X-axis convoy fixture checks that a transient callback does not end a safe convoy. A connected Godot/Python fixture forces a bumper overlap on a coverage-success frame and verifies collision attribution, individual penalties, terminal observation and the next reset episode. These checks cover the supported axis-aligned local scene and do not establish a general collision-free guarantee.

The joint diagnostics record overlapping denial causes. For each denied request, the coordinator adds that request to the selected set and checks whether it would cause a same-cell, swept-center or box conflict. More than one cause can apply to one denial. Box-only denials have no same-cell or center conflict in that checked set. Infeasible denials are counted separately when no safe selected set exists.

The raw predicted box-only metric counts pair-interval predictions that have a box conflict without a same-cell or center conflict. The observed bumper callback counter counts peer callbacks received before terminal capture, including those classified as transient. These counts have different units and are not matched individual events. Physical callbacks can arrive after terminal capture, so the callback count is not a complete record of every contact.

The bounded joint trace records request classification, decision mask, selected paths as numeric coordinates, denial causes, and subsequent measured positions, displacements and velocities. Trace collection is optional and off by default. Predictions and diagnostic checks do not change PPO's sampled request.

## Domain randomization

When `observation_ages` is enabled, the observation ends with the own localization age followed by one age per tracked teammate, in the same sorted order as the teammate state slots. Ages are simulation ticks divided by 120 and clipped to [0, 1]. Missing teammate slots use 1. Localization without an active domain model has age 0. Existing feature and mask offsets remain unchanged. The schema gains the `_ages_v1` suffix, and checkpoints trained without these features retain the original shape when the option is disabled.

The optional exploratory profile retains observation dimensions. In the experimental estimated safety mode, the action-mask bits use delivered occupancy and treat unknown cells as unavailable. Coverage observations use estimated occupancy and the declared grid volume, while independent mission scoring uses simulator truth. The legacy and enforced modes retain their original static mask semantics. See the [domain randomization guide](domain_randomization.md) for timing, ranges and limitations.
