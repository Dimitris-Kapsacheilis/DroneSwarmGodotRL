# Project roadmap

**Current priority — robust three-drone forest coverage with moving obstacles.** Start by reproducing one crossing in Godot, including a drone that waits in the obstacle’s path. Use that case to verify timing, collision detection, sensing and coverage accounting before training PPO. In parallel, define what the intended aircraft can actually observe and execute.

The mission target is **95% coverage**. Measure how often the swarm reaches it, what safety interventions it required, and how many decisions and simulated seconds it took. A fast policy that fails difficult maps must remain visible in the results. Real flight remains an unverified goal. No test campaign can promise zero risk.

## Implementation order

[Current baseline](#current-baseline) records the existing results. The seven milestones below are proposed. Use the evaluation rules from stage 6 throughout development. Physical testing requires a separate decision.

| Order | Work | Evidence to advance |
| --- | --- | --- |
| 1 | [Preserve the baseline and define the interface](#1-baseline-and-interface) | Frozen replay, documented inputs, time units, two episode limits and a reproducible scenario record |
| 2 | [Build the first moving-obstacle scenario](#2-moving-obstacles-in-godot) | One mover, known contact and near-miss cases, repeatable resets, correct coverage and terminal outcomes |
| 3 | [Make motion observable and train avoidance](#3-learning-with-moving-obstacles) | Verified observations, held-out encounters, safe waiting followed by resumed exploration, static regression results |
| 4 | [Add seven sources of uncertainty](#4-domain-randomization) | Measured sensitivity to each source, calibrated profiles where data exists, combined fault tests |
| 5 | [Improve frontier assignment](#5-obstacle-aware-frontier-assignment) | Paired comparison of route costs, assignment stability and computation time under the same safety rules |
| 6 | [Qualify a simulation candidate](#6-evaluation-and-model-selection) | Locked evaluation protocol, independently trained runs, failure review and reproducible traces |
| 7 | [Validate transfer in stages](#7-sim-to-real-validation) | Independent simulator evidence, bench results and separate platform-specific reviews |

Keep the current models and static suite usable at every stage. Introduce changes behind opt-in settings. Start the [operating envelope review](#gate-a-operating-envelope-and-failure-policy) and calibration plan in stage 1. Confirm the assumptions again before hardware tests.

## Current baseline

The coverage launcher is [Start-ForestCoverage.ps1](training/Start-ForestCoverage.ps1). Both saved PPO policies use shared weights, asynchronous macro decisions and `adjacent26`. The coordinated run adds greedy frontier assignment, 60% shared and 40% individual discovery credit, and enforced joint safety. Simultaneous observers split individual credit for a newly seen voxel. The individual term scales with swarm size.

The following local results use [forest suite v2](training/experiments/forest_coverage_100_v2.json). The 100 layouts and start hashes match across all nine complete evaluations. Sampled rows in this table use policy seed 19213. The sweep is scripted.

| Configuration | Safety | Reached 95% | Episodes with a collision | Decisions per drone to success | Ticks to success |
| --- | --- | ---: | ---: | ---: | ---: |
| Coordinated PPO, sampled | Enforce v2 | 100/100 | 0 | 1,034 | 1,235 |
| Coordinated PPO, deterministic | Enforce v2 | 81/100 | 0 | 2,607 | 2,721 |
| Original PPO, sampled | Legacy | 95/100 | 5 | 2,136 | 2,594 |
| Original PPO, deterministic | Legacy | 38/100 | 36 | 7,058 | 7,302 |
| Boustrophedon | Legacy | 100/100 | 0 | 944 | 958 |

Effort columns are means over successful episodes. Coordinated sampled PPO completed **500/500** trials across policy seeds 19213–19217 with zero recorded collisions, averaging 1,030 decisions per drone and 1,231 ticks. These are five samples per map from one trained model. The same checkpoint's deterministic policy reached the accepted-move limit on 16 maps and the shared time limit on three. Keep both modes in the benchmark. The sweep remains the faster static reference.

**Comparison limits.** The suite disables no-fly zones (NFZs), uses action repeat 1 and caps the episode at 12,000 shared steps. Coordinated PPO retained a separate 10,000 accepted-move limit per drone. The original PPO and sweep used 12,000. The coordinated training run used 10,000 shared steps. Different limits, safety modes, training budgets and policy inputs prevent isolating the effect of any one improvement. Treat these frequently inspected maps as a regression set.

| Saved file under `successful models/` | Training run under `training/runs/` | Training decisions | SHA-256 prefix |
| --- | --- | ---: | --- |
| `forest_coordinated_best.zip` | `forest_coordinated_v1_20261221_205148_a909bf` | 6,206,898 | `0016c6acaad5` |
| `forest_coverage_best.zip` | `forest_coverage_block_20261217_182729_3bce5f` | 38,106,133 | `06e338f4800d` |

Keep the full hashes, parameter files and contracts with the checkpoints. Local evidence lives in `training/runs/analysis/forest_comparison_20261222/`. Its `sources.json` identifies the evaluation folders containing `episodes.csv` and `parameters.txt`. Generated runs are ignored by Git. The [three-map safety pilot](docs/adjacent26_v2_pilot.md) is a separate diagnostic.

## 1. Baseline and interface

### Freeze the reference behavior

- Replay a small selection of the static cases with each checkpoint's own run settings before adding movers. Record ordered observations, requested actions, starts, grants, rewards, contacts and terminals. Include a deterministic failure with few denials (8000014) and one with repeated denials (8000068). Inspect traces before attributing either to a specific cause.
- Preserve the existing enforced scope in [swarm_test.gd](scenes/swarm_test.gd). It requires three drones, unit cells, macro coverage, repeat 1, `adjacent26` and the legacy radius-three sensor. Changing sensor geometry, roster or timing needs a separately validated configuration. Keep existing guards until that work is complete.
- The recorded schema `adjacent26_v1_clearance_v3` has 138 values. [AdjacentPolicy](training/adjacent_policy.py) reads the last 27 as static availability bits, including hold at index 6. Keep these bits exact and in order. Never add noise to a mask or use a transient blockage as permanent map knowledge.
- Separate simulation time, decision time and wall time. The saved settings give `4 / 240 = 1/60` simulated second per physics tick. Shared steps correspond to physics ticks here because repeat is 1. [Training diagnostics](training/diagnostics.py) sum drone decisions while [evaluation](training/evaluate.py) averages them. Record per-drone counts and team totals. Holds, denials, busy ticks and accepted moves have different meanings.

### Make each trial reproducible

1. Define a versioned coverage scenario record in `training/experiments/`. Include map family and seed, starts, mover shapes and motion schedule, enabled uncertainty sources, units, distributions, safety and sensing modes, both caps, action timing and expected trial count. Reject unsupported combinations or missing fields at launch.
2. Pass the same configuration through `Start-ForestCoverage.ps1`, `train_sb3.py` (`ENV_OPTIONS`), `evaluate.py` and `scenes/swarm_test.gd`. Return effective settings from Godot and verify them before rollout. Keep mission scoring in Godot. Keep sampling schedules and experiment selection in Python.
3. Derive separate random streams for layout, starts, movers, each disturbance, training initialization and policy sampling. Key environmental draws by scenario, episode, entity and simulation time where appropriate. Worker order, rendering, retries and different action counts must not change the disturbance schedule. Save resolved values and seeds.
4. Extend [contract validation](training/contracts.py) for changed observation semantics, dynamics, geometry, mask rules, scoring and timing. Separate invariant interface versions from per-episode draws. Record source and binary identities, dependencies, policy digest and configuration. Reject incompatible resumes even when tensor sizes match. Update [the RL interface](docs/rl_interface.md), workflow docs and tests with future code changes.

### Define the information available to the policy

Maintain an input inventory for position, velocity, battery, peer tracks, obstacle tracks, map, coverage, frontiers, static mask and safety decisions. For each, record the producer, frame, units, update period, timestamp, uncertainty, missing-data behavior and whether it is available on the target system.

- **Simulation truth** drives physical contacts and independent scoring. Keep it available for diagnostics.
- **Estimated state** drives the candidate policy, frontier allocator, planner and operational safety checks. Derive relative features from consistent timestamped estimates. Keep unknown, observed free and occupied cells distinct. Explicitly declare whether a surveyed map is available.
- **Privileged tests** may use exact simulator state to isolate errors. Label them separately. In a transfer test, hide future mover routes, exact unseen geometry and true peer states from every decision path, including masks and the safety coordinator. Rendering fog does not limit policy access.
- **Acceptance test** — change an unseen obstacle or withhold a peer update while keeping the observed history fixed. Policy inputs and proposed actions under a fixed sampling stream should stay unchanged until information arrives. The independent contact monitor must still detect a real simulated overlap.

## 2. Moving obstacles in Godot

### What already exists

[ObstacleSpawner.gd](scripts/ObstacleSpawner.gd) returns after building a forest. Its generic branch also tests `rng.randf() < 0.0`, so it never selects a mover. The scene already references ground and air prefabs. [MovingObstacle.gd](scripts/MovingObstacle.gd) has six patterns, but uses global random draws and directly changes the parent transform. [ObstacleTag.gd](scripts/ObstacleTag.gd) estimates velocity by differencing positions, assigns process-wide IDs and uses wall time in its payload. Reuse these pieces only after making reset, timing and geometry explicit.

### First implementation milestone

Build a fixture on an open grid with one axis-aligned box translating across a single drone's route. Keep the other two drones clear. Run the same crossing with a safe time offset, a collision between tick endpoints, and a mover entering a stationary drone's cell. Then place that fixture in a seeded forest. The first deliverable is a replay with known outcomes and the checks below.

| Fixture | Independent expectation |
| --- | --- |
| The drone and box cross the same point at different times | No contact when the shapes remain separated. Check for unnecessary intervention. |
| They overlap halfway through a tick with clear endpoints | An unfiltered geometry fixture detects contact. With enforcement, the conflicting request is denied or the trial is marked infeasible. |
| A box moves through a waiting drone | The safety check evaluates the stationary path and records any infeasible stop. |
| A collision and the 95% threshold occur on the same tick | Collision wins, no completion bonus, one terminal event, correct individual penalties and a clean next episode. |
| The obstacle clears while the drone remains still | The next scheduled scan reveals newly visible cells without counting prior discoveries twice. |

#### A. Spawn and reset

1. Keep static map construction independent. Add a dedicated mover pass in [SwarmController.reset_environment](scripts/swarm_controller.gd) after valid drone starts are known and before finalizing trial identities. Avoid double creation during scene startup, trainer configuration and automatic resets. Keep the AirSim shared arena unchanged until both sides support the same motion record.
2. Start with one authored route defined by simulation timestamps, positions, pauses, collider dimensions and a stable episode-local ID. Derive position from elapsed simulation time. Initialize the first pose and velocity before the first observation. Split turns into segments and bound speed and acceleration. Avoid teleporting between route endpoints or jumping to a random orbit phase.
3. Give the scripted motion a single owner. Both current moving prefabs are `RigidBody3D` with ten-unit box shapes before scaling. For prescribed motion, evaluate [Godot 4.3 AnimatableBody3D](https://docs.godotengine.org/en/4.3/classes/class_animatablebody3d.html) with the actual obstacle layer and drone masks. Derive half-extents and offsets from enabled collision shapes. Keep visual rotation separate from axis-aligned collision geometry. Reject unsupported shapes until covered by tests.
4. Validate the entire swept route against boundaries, fixed obstacles, NFZ rules and other scripted routes. Protect all drone starts, including the first response interval. Use bounded seeded retries, record failures and reject invalid scenarios explicitly. Keep deliberately unavoidable contacts in a separate diagnostic suite.
5. On reset remove old movers, disconnect stale callbacks and clear paths, timestamps, track histories, caches, queues, denial ages and previous poses. Preserve the static map identity separately from mover initial state, route and disturbance hashes. Verify episode two starts exactly like a clean launch of its seed.

#### B. Keep coverage independent of temporary occupancy

[GridManager](scripts/grid_manager.gd) can erase discoveries and recompute the traversable count when a cell becomes statically blocked. Repeated static registration of a mover would corrupt discovery credit.

- Freeze the mission's eligible voxel set after static map generation. Validate that 95% is attainable under the declared sensing and reachability rules. Reject impossible benchmark layouts before evaluating any policy.
- Maintain a separate transient occupancy layer for sensing and a time-indexed prediction for planning. Update the old and new footprints together. Handle overlapping movers with per-cell owners or equivalent counts. Moving through a visited cell must preserve its visit history and the denominator.
- Extend line-of-sight checks for temporary occlusion. Invalidate `_last_coverage_scan` when occlusion or sensor state changes, even for an idle drone. Sample new measurements at the configured sensor cadence. A repeated observation request must not create another scan.
- Test a box hiding an unvisited voxel, uncovering it, then returning. The voxel earns credit once after becoming visible. Simultaneous observers still split credit. Passing over a visited voxel cannot create negative progress or a second reward.

#### C. Define the physics interval

Make the update order explicit across [the world](scenes/swarm_test.gd), [Navigator](scripts/navigator.gd), [SwarmController](scripts/swarm_controller.gd) and [Sync](addons/godot_rl_agents/sync.gd). The world currently revalidates at priority −100, the swarm checks peers at 90 and Sync collects transitions at 100. Verify the order with a trace, including sensors and callbacks.

1. At the interval start, retain the previous poses and deliver only measurements and commands whose timestamps are due. Use one immutable snapshot for all drones. A pending action can span multiple intervals.
2. Predict motion from available tracks and revalidate all active paths. Integrate each mover and drone once over the same simulated interval. Record realized endpoints, velocities and any intermediate turns.
3. Check actual swept contacts before terminal capture. Update transient occupancy and sample sensors at their declared phase. Resolve collision and other failure flags before awarding success. Capture terminal observations, per-drone penalties and world events before a single shared reset.
4. Prove that pausing for Python, rendering, changing worker count or replaying a trace cannot advance mover clocks or duplicate a measurement. Compare one-worker and multi-worker results with identical scenario keys.

#### D. Close the gap between prediction and contact

Current [joint arbitration](scripts/adjacent_joint_coordinator.gd) checks combinations of drone requests and waits. Its paired swept boxes cover **drone pairs**. [The controller](scripts/ai_controller_3d.gd) samples predicted obstacle center distances. In adjacent26 the nominal prediction interval is one decision tick at repeat 1. A three-axis diagonal at the saved speed can take two ticks. The current hold clearance observation also returns a fixed positive value.

- Extend the candidate check to cover granting, denying, holding, finishing an earlier move, remaining at the destination and stopping. Include sensing age, command delay, travel time and braking. Revalidate each tick, including when all drones are idle. A wait can be unsafe when a box moves toward the drone.
- Use [swept_boxes](scripts/adjacent_joint_geometry.gd) for linear intervals with supported world-aligned extents and actual offsets. Test the applicable drone body and bumper against the mover explicitly. The peer helper skips body–body pairs. Subdivide turns or use a validated conservative bound. Test touching, zero relative speed, near misses and fast crossings.
- Maintain separate **predicted clearance** and **measured contact** records. Inflate predictions using measured tracking error, age and bounded motion uncertainty. Score actual contact using true shapes and realized motion. Reconcile callbacks by episode, interval and entity pair so a delayed callback cannot trigger a duplicate penalty or contaminate the next episode.
- Recheck any fallback against drones, obstacles and boundaries. If no supported action or stop is feasible, record a distinct safety-infeasible terminal in simulation. Never score it as a collision-free success. Track proposals, interventions and observed contacts separately.
- Version the changed geometry. The helper's `VERSION` constant says v1 while the enforced run settings identify `adjacent_joint_boxes_v2`. Reconcile the identifiers before extending them and preserve the historical meaning of saved contracts.

## 3. Learning with moving obstacles

### Give PPO enough information to choose

The current controller exposes the three nearest obstacles with relative position, relative velocity, closing speed and closest-approach distance. It draws from the entire obstacle group, so trees can displace an approaching mover. The directional clearance block covers six axis moves and hold. It omits the 20 diagonals available to PPO.

1. Measure how often an approaching mover is missing from those slots. As a controlled comparison, reserve separate mover slots and rank tracks by predicted time to closest approach and clearance, with stable ID tie-breaking. Keep static tree information. Include validity, age, size, uncertainty and signed clearance for waiting as well as movement. Distinguish stale, absent and stationary tracks.
2. Compare the existing policy with a versioned observation containing short timestamped track histories and the last request, executed outcome and reason for intervention. Test noisy velocity, occlusion, track swaps, more movers than slots and loss of all tracks. Report saturation and missing-track rates. Keep the static mask at the tail.
3. Try recurrence only if history helps with hidden motion. The existing trajectory GRU decodes a plan within one decision. Persistent memory requires per-drone hidden state, sequence-aware PPO batches and resets at episode boundaries. Verify no information crosses agents, workers or resets.

### Curriculum and learning signals

Begin with stages 0–2 below. Add the relevant [randomization modules](#4-domain-randomization) before stages 4–5. Use validation scenarios for promotion and keep the final test set sealed. Reserve forest seeds 8000000–8000099 for evaluation. Generate similar training encounters with independent seeds.

| Stage | Train on | Check before increasing difficulty |
| --- | --- | --- |
| 0 | Random static training forests | Reproduce coverage, intervention and time distributions on separate validation maps |
| 1 | One slow, visible crossing with varied phase and a clear alternate route | Yield or detour when needed, continue straight on non-conflicting crossings |
| 2 | Head-on, overtaking, narrow passages, temporary blockage and clearing | Resume after the obstacle clears, avoid indefinite holds and repeated rejected requests |
| 3 | Several movers, simultaneous peer conflicts, stops and bounded turns | Maintain separation even when a wait is unsafe or the closest track changes |
| 4 | Occlusions, tracker noise, delayed updates and lost messages | Detect stale information, recover after reacquisition and record infeasible situations |
| 5 | Mixed disturbances and unfamiliar map families | Meet predeclared validation limits in every difficulty group while retaining static performance |

- Include encounters that require a decision, matched harmless passes and static episodes throughout. Log realized encounter counts. A route that never intersects the swarm's operating region provides little evidence of avoidance. Vary timing and direction so a fixed delay cannot solve every case.
- Start with the current discovery reward. Log each component before adding a bounded penalty for predicted close approaches or repeated unsafe requests. The current revisit and time costs can punish useful waiting. Test reducing revisit cost only during justified yielding, retaining elapsed-time cost and checking for idle reward exploits. Measure time from clearance to renewed discovery. Vary one term per experiment.
- Keep the PPO sample as the requested action with its original log probability. Log executed actions, voluntary holds, forced waits, rejections and in-flight aborts separately. Preserve [Macro PPO](training/macro_ppo.py) discounting over elapsed ticks and time-limit bootstrapping from the terminal observation. Test delayed moves against the collector's 256-tick drain limit. Log discarded partial decisions so long actions cannot disappear from analysis unnoticed.
- Compare a frozen policy, fresh training and compatible fine-tuning. Version any explicit weight transfer into new input layers and evaluate it separately from resume. Keep a fixed fraction of prior stages, replay difficult **scenarios** with fresh on-policy rollouts and retain a rollback checkpoint. Advance on repeated validation results using the [selection rules](#6-evaluation-and-model-selection), never on training reward alone.

## 4. Domain randomization

**Goal** — measure sensitivity first, then train against the failures that matter. Keep three profiles separate. The nominal profile reproduces today's simulator. A calibrated profile samples from measured conditions. A stress profile deliberately goes beyond those measurements and is reported separately. Until there is hardware evidence, label ranges as exploratory.

For each parameter, specify physical units, reference frame, distribution, bounds, sampling cadence, correlations, calibration source and validity period. Fit from one set of timestamped logs and check against separate traces. Preserve correlations such as a shared gust, device-specific bias or reduced endurance under load. Run each source alone, then selected interactions, then the combined profile. Keep clean episodes in training. Record failures as well as mean performance.

For each source, run a paired sensitivity test on the frozen policy before retraining. Keep map, mover, start and sampling seeds fixed. Change one severity level at a time, then repeat with the randomized policy on both clean and disturbed trials. Compare where performance first degrades. Prioritize combinations such as stale tracks during a crossing, wind during braking, and low reserve during a detour.

### 4.1 Localization

- Generate one estimate per sensor update from true pose and velocity, then add per-vehicle bias, correlated drift, noise, dropouts and occasional estimator resets. Include shared frame errors separately. Apply perturbations in physical units before normalization.
- The controller's optional `obs_noise` currently perturbs individual normalized values. Avoid double injection. Recompute peer vectors, voxel indices, frontier vectors and planner clearance from the same estimates. Record estimate age and quality.
- **Verify** zero-error equivalence, drift across cell boundaries, recovery after relocalization and disagreement between agents. Report position and velocity error, wrong-cell rate, stale time and true minimum clearance.

### 4.2 Sensing and map quality

- Model scan cadence, range, field of view, mounting transform, occlusion, missed returns and false detections. Separate sensor observations of free space from obstacle tracking. Use the existing sphere, box and cone as reference geometries. Changing the enforced sensor contract requires new tests.
- Maintain an estimated map for the policy and an independent coverage record of truly eligible cells with valid observations. Ground truth can score simulated discoveries but must never supply hidden frontier or completion information to the deployed decision path.
- **Verify** a tree shadow, a stationary observer behind a passing mover and a false free-space return. Report missed hazards, false alarms, estimated versus verified coverage and premature claims of 95% completion. Define how a physical mission will estimate completion without simulator truth.

### 4.3 Communications and end-to-end delay

- Timestamp capture, publication, receipt, inference start and finish, command issue, acceptance and realized motion. Model per-link queues, different update rates, jitter, bursts of loss, duplication and reordering. Expire old data and reject cross-episode packets.
- Delay frontier assignments, teammate data and map updates consistently. Document whether arbitration runs centrally or per vehicle. A disconnected drone cannot rely on a perfectly synchronized central decision. Compare explicit observation-age inputs with timing randomization alone, informed by [Sandha et al.](https://proceedings.mlr.press/v155/sandha21a.html).
- **Verify** stale commands, missing acknowledgments, clock jumps, partitions and reconnects. Report age percentiles, missed deadlines, duplicate exploration and recovery time. Inject delays using simulation time. Sleeping in Python while Godot is paused does not model motion during inference.

### 4.4 Motion and dynamics

- The RL Navigator freezes the body and moves toward a cell center at up to 100 world units per simulated second, clamped to one cell per tick. The recorded 20.5-second mean is a simulated benchmark time. Establish physical scale, command interface and feasible motion from the selected platform before making endurance or flight-time estimates.
- Add a tracking model with response delay, acceleration and braking limits, turn and climb limits, tracking error and per-vehicle variation. Define waypoint tolerance, overshoot, acceptance, cancellation and timeout. Use the same execution assumptions for prediction and revalidation, then test model mismatch deliberately.
- **Verify** steps, diagonal moves, reversals, stopping and interrupted segments against withheld response traces. Measure lag, stopping distance and tracking-error tails. Recalculate tick budgets, reward time scales, discount horizon and safety margins when movement duration changes. Preserve historical timing for old checkpoints.

### 4.5 Wind

- Combine persistent wind, spatially correlated gusts and vehicle-specific response in the motion model. Keep the same wind field available to every controller in a paired trial. Sample it at each vehicle's true location and time. Expose only available estimates.
- **Verify** calm replay, a common gust and different disturbances across the map. Include crosswind during a turn and gusts during a wait. Measure displacement, recovery, energy cost and loss of separation. Check that fitted tracking noise does not already contain the same wind effect.

### 4.6 Map geometry and starts

- The forest generator already varies count, height, width and placement. Extend it with clustered trees, uneven terrain, corridors, irregular boundaries, different map extents and dispersed starts. Log requested and realized geometry, reachable volume and valid start sets. Reserve whole families for evaluation.
- **Verify** coordinate scaling, sensor visibility, clearance at diagonal corners, frontier reachability and baseline lane spacing. Check contract fields for grid size and distance scaling before using another map size. Report generation failures and results by realized density and passage width.

### 4.7 Battery and reserves

- [Drone](scripts/drone.gd) currently subtracts elapsed seconds. The saved coverage runs used about 16,667 simulated seconds of battery. Introduce measured usable energy, hover draw, acceleration, climb, payload, wind and temperature effects where supported by data. Track estimated charge and its uncertainty separately from true energy.
- Define a conservative reserve and a reviewed contingency for each vehicle. Specify whether mission completion requires recovery. Log reaching 95%, starting recovery and finishing with reserve as distinct outcomes. Keep the original coverage criterion available for comparisons.
- **Verify** known energy integrals, idle consumption, a weak battery in one drone, estimation bias and loss of a recovery path. Report energy per verified voxel, minimum remaining reserve and aborted missions.

## 5. Obstacle-aware frontier assignment

[GridManager.assigned_frontier](scripts/grid_manager.gd) greedily selects the closest drone–frontier pair by straight-line distance once per physics frame. Targets must be three cell widths apart. If a drone has no distinct target it retains its nearest-frontier observations. The first target informs PPO and progress shaping. PPO still chooses the action.

1. Build a graph of feasible 26-neighbor edges using the same corner and clearance rules as `trace_direct_cells`. In partial-map tests use estimated occupancy and an explicit unknown-space policy. Select representative frontier cells or reachable observation positions from which a sensor can actually see them.
2. Compute travel costs to a bounded candidate set with Dijkstra’s algorithm from each drone, or A* for a short list of individual targets. Compare cost in decisions with cost in predicted ticks. Include diagonal duration and clearance. Cache static connectivity by map revision and distances by source cell and revision. Refresh when a relevant route, source or target changes.
3. For three drones, enumerate feasible shortlists with distinct targets and separation constraints. Compare against greedy assignment using the same costs. Include an unassigned option, stable tie-breaking, a switching cost and immediate release of observed or unreachable goals. Test a single small remaining pocket where three separate assignments are impossible.
4. Predict temporary occupancy over a bounded horizon. Compare waiting with a detour and replan as estimates age. Keep long-term map connectivity intact. Measure assignment changes, excess travel relative to a feasible route, stale targets and missed computation deadlines.
5. The current Euclidean progress reward can penalize an initial detour. Compare it with route-distance progress to the **same goal on the same map snapshot** across a decision. A target swap, newly opened shortcut or stationary map update must not generate progress credit. Test changes to assignment, next-waypoint observations and reward separately.

**Fixtures** — a near frontier behind a tree versus a farther one in open space, a blocked diagonal, an unreachable pocket, equal-cost assignments and a corridor that reopens. Require deterministic ties across drone order, timely invalidation and a bounded fallback when search exhausts its budget.

## 6. Evaluation and model selection

### Experiments in order

1. Reproduce the static reference with new features off. Extend the fixtures in `training/tests/` for joint geometry, bumper timing, sensor occlusion, frontier credit and macro rollouts. Add a connected [Godot/Python check](training/check_env.py) for collision on the completion tick and reset. Run the existing [project checks](training/Test-Project.ps1) after targeted fixtures. Add new tests to that launcher when implemented. Include headless and rendered replay checks where supported.
2. Add a separate versioned dynamic suite. Keep [forest v2](training/experiments/forest_coverage_100_v2.json) unchanged. The current evaluator treats `--forest_suite` and `--manifest` as mutually exclusive. Extend the evaluator deliberately for motion schedules and repeated policy seeds.
3. Match map, starts, mover schedule, disturbances, sensor access, safety rules, both caps and episode duration. Extend [trial pairing](training/benchmark.py) beyond scenario, seed and episode. Include motion, uncertainty and repetition identifiers. Replay the same external events at the same simulated times even when policies take different paths. Reject missing, duplicate or mismatched trials. Verify full checkpoint hashes and each run's effective contract.
4. Compare both PPO models in both modes and [Boustrophedon](training/coverage_sweep.py) where compatible. The sweep remembers blocked cells from static masks. Give temporary hazards an expiry path and report any adapted sweep as a new variant. Disclose privileged inputs or incompatible settings. Keep historical results separate from matched ablations.
5. Hold safety fixed and compare the four combinations of coordinated frontiers on/off and individual credit 0/0.4. Then test motion observations, training curriculum, randomization and route-aware assignment independently. Compare safety modes separately in simulation. Keep training budgets and evaluation exposure comparable.
6. Use disjoint training, curriculum validation and locked final sets. Reserve unseen routes, layouts, starts and disturbance combinations. A suggested first study uses 3–5 independent training seeds per configuration and multiple policy seeds per sampled model. Keep maps as paired units and account for repeated trials within each map and model. Report uncertainty across trained models following [Agarwal et al.](https://arxiv.org/abs/2108.13264).

### Decide what passes before training

| Question | Required reporting |
| --- | --- |
| Did the mission succeed? | All attempted episodes, verified 95% success, final coverage, accepted-move cap, shared timeout, infeasible stop, energy failure and invalid scenarios separately |
| Was progress efficient? | Median, mean and 95th percentile of per-drone and team decisions, physics ticks and simulated seconds to 95%. Include paired differences on common successes, time from 80% to 95%, stalls and all-trial success by time budget |
| Did the swarm encounter movers? | Encounters per simulated hour, closest surface clearance, near misses, collisions by cause and severity, wait duration and time to resume after clearance |
| How much did safety enforcement do? | Unsafe proposals per valid request, denials, forced versus voluntary holds, aborts, longest denial streak, deadlocks, missed contacts and false interventions |
| Can it run on time? | Sensing-to-execution delay, planner and inference percentiles, worst observed latency, deadline misses, stale state, memory and recovery behavior on target compute |

Define encounter and near-miss thresholds in physical units and count a continuous event once. Set explicit validation limits per difficulty group, minimum exposure, allowable static regression and confidence requirements before selecting a model. Block advancement for any unexplained contact, invalid scoring, missed mandatory intervention or unreviewed safety limit. Archive failed traces and turn each confirmed defect into a regression case.

Choose among candidates that pass safety and completion criteria using paired efficiency and tail latency. The current `best_model.zip` tracks rolling training return. The existing [checkpoint selector](training/freeze_benchmark.py) requires a standard scenario and ranks on that subset. Add a forest-specific selection rule and test that incomplete trials cannot win. Freeze the selected artifact and protocol before the final test. Any tuning on final outcomes requires a new untouched set. Zero observed collisions remains a finite observation, even across many replications.

## 7. Sim-to-real validation

**Present capability.** [The AirSim bridge](docs/airsim_bridge.md) mirrors Godot poses and waypoints. [The Python server](tools/airsim/swarm_bridge.py) sets vehicle poses. Godot retains motion, scoring, safety and reset authority. The shared arena provides fixed geometry. OctoMap visualization does not feed the coverage planner. A mirror acknowledgment confirms packet handling. Aircraft command execution requires separate evidence. Independent dynamics, synchronized moving obstacles and physical flight remain future work.

### Gate A operating envelope and failure policy

Select the aircraft, firmware, estimator, sensors, compute, network, mission area and operator roles. Keep a hazard register with each failure's trigger, detection source, maximum tolerable delay, response, verification case, residual risk and reviewer. Derive limits from measurements and the intended operating environment. An unknown critical limit blocks progression.

- Specify map scale and origin, gravity axis, frame transforms, heading conventions, command units, vehicle IDs and capabilities. Document where the allocator and joint coordinator run and how the system behaves when either is unavailable.
- Define limits for tracking error, separation, speed, braking, obstacle motion, wind, localization uncertainty, telemetry age and reserve energy. Budget sensing, transport, inference, scheduling, actuation and braking together. Check the worst credible closing distance during that delay plus stopping distance, body extents and uncertainty against available free space. Reject scenarios outside the reviewed envelope.
- Assign an independent supervisor and operator intervention path. Specify who can issue commands, how stale commands expire, who can stop the trial and how control is handed back. Validate containment, operator override and the selected platform's native failsafes independently of PPO. A hold, return or landing can itself conflict with an obstacle. Review each contingency in context.

### Gate B data path without actuation

1. Replay known poses through [Godot's bridge](scripts/airsim/swarm_bridge.gd) and the [AirSim API coordinate convention](https://microsoft.github.io/AirSim/apis/). Godot east/up/south maps to north/east/down as `(-z, x, -y)`. Test unit axes, origin offsets, yaw wrap, body versus world velocity, per-vehicle origins, waypoint offsets, timestamps and round trips. Wrong signs or unit conversions must fail fixtures.
2. Define state and command messages with schema, episode/session ID, vehicle ID, monotonic sequence, capture time, frame, units, validity, deadline and acknowledgment. Distinguish received, accepted, executed, expired and cancelled commands. Reject duplicates, nonfinite values, stale or future timestamps, unknown vehicles and previous-session messages. Test clock skew and restart.
3. Exercise the mock bridge, then a live mirror in the shared arena. Check static geometry alignment, pose error, missing vehicles and sensor timing. Add a negotiated mover capability and compare timestamped obstacle poses, sizes and occlusion on both sides before claiming dynamic parity. Mark unsupported scenes explicitly.
4. [TraceReview](training/trace_readiness.py) is an offline rejection check. Its input differs from the bridge's packet and acknowledgment JSONL. Define a tested conversion or capture the missing telemetry at source. Never synthesize successful health, acknowledgment or intervention flags. Reject empty, partial or malformed evidence. A valid review still needs human assessment.

### Gate C independent closed-loop simulation

Provide a separate simulation adapter where the simulated flight controller executes bounded waypoint requests and returns measured state. Stop overwriting poses during the trial. Keep one authority for dynamics and clocks. Verify command expiry, tracking and recovery under real elapsed delays even when the policy process pauses. Compare matched Godot and AirSim cases by trajectory error, clearance, coverage, intervention cause, decision latency and energy. Investigate discrepancies before changing the policy.

| Injected fault | Evidence required before progressing |
| --- | --- |
| Frozen estimator, jump or frame mismatch | Invalid estimate detected within the reviewed budget, affected commands inhibited and fault recorded |
| Lost peer, stale allocator or split network | No assumption of fresh peer intent, bounded response for every vehicle and coordinated recovery review |
| Late inference, dropped acknowledgment or process crash | Independent watchdog responds, expired commands cannot execute after reconnect |
| Mover changes direction during a wait or stop | Predicted fallback rechecked, contact and infeasibility distinguished, no false success |
| Wind, weak battery or blocked recovery route | Reserve and containment rules applied, unsafe continuation rejected |
| Operator intervention during a fault | Operator authority retained across restart, no automatic resumption of mission commands |

Use software-in-the-loop tests with the chosen controller where supported. Repeat these faults individually and in credible combinations. Compare estimated versus independently measured motion and contacts. Close every safety-critical discrepancy or restrict the operating envelope and repeat the affected tests.

### Gate D hardware-in-the-loop and supervised review

Follow [deployment readiness](docs/deployment_readiness.md). Test the actual compute, flight controller, firmware, radios and logging on a secured bench with propulsion physically inhibited. Repeat fault injection under peak compute load, long runs, power cycling and reconnection. Verify end-to-end delay, intervention authority and safe reset. Recheck firmware-specific behavior against its documentation. For example, PX4 documents [hardware-in-the-loop](https://docs.px4.io/main/en/simulation/hitl) and [failsafe behavior](https://docs.px4.io/main/en/config/safety) separately. Platform choice remains open.

Physical tests require a separate reviewed plan, qualified supervision, applicable permissions, containment, named stop authority and independent intervention. Start with a single vehicle under controlled conditions. Require fresh approval before multi-vehicle or moving-obstacle trials. Use controlled surrogates and keep bystanders outside the test area.

**Evidence to retain at every gate** — hardware and software versions, model and configuration hashes, calibration data, scenario definitions, time-aligned traces, incident review, pass/fail decision, owner and rollback version. Reopen affected gates after changes to the platform, firmware, policy, sensing, timing, networking or safety logic. Stop progression if evidence is missing or a critical failure remains unresolved.

## Other project work

Keep these workstreams separate from the first coverage milestones. Reuse sensing, time, motion and communication components. Keep coverage credit, patrol heat and route scoring mission-specific.

- **Patrol** — retain [Start-Patrol.ps1](training/Start-Patrol.ps1) and [Test-Patrol.ps1](training/Test-Patrol.ps1). The [draft patrol benchmark](training/experiments/patrol_v1.json) needs a seed-history review and frozen selection. Run long enough for repeated qualifying revisits, currently separated by 12 seconds by default. Track heat, cold time, survival, revisit coverage and rejected moves against matched references. Short smoke runs establish integration only.
- **Graph MARL** — the trajectory path already includes [one-hop graph features](training/graph_policy.py) and fixed rosters. Establish the reproducible patrol baseline before comparing shared, flat, graph and no-message policies on unseen maps and swarm sizes. A graph policy for adjacent26 would need its own interface and tests.
- **Following and formation** — [seeded route missions](docs/route_missions.md), scoring, fixtures and reference replay already exist. Full matched comparisons and independent training runs remain pending.
- **Maintenance** — follow [project layout](docs/project_layout.md) and [benchmark protocol](docs/benchmark_protocol.md). Keep generated runs under `training/runs/`, use fresh exports and preserve versioned replay. Report which regression checks ran for each revision and distinguish fixture passes from evidence of learning.
