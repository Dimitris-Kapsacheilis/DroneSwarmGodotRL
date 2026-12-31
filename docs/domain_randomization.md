# Domain randomization for forest coverage

## Start a run

Randomization is **off by default**. The existing forest launcher and saved models remain usable. Start a new experiment to keep the comparison clear.

```powershell
.\training\Start-ForestCoverage.ps1 -DomainRandomization -AdjacentSafety enforce -CoordinatedFrontiers -IndividualDiscoveryFraction 0.4 -ExperimentName forest_domain_v1
```

The launcher chooses a nominal episode with probability 0.2 when randomization is on. Set `-DomainCleanFraction 0` for fully randomized episodes or `-DomainCleanFraction 1` for nominal episodes. Use `-DomainRandomization:$false` or omit the switch for the original simulator behavior. The fraction only applies when the switch is on. Training can use the usual parallel worker setting.

For a single-source sensitivity run, select sources explicitly.

```powershell
.\training\Start-ForestCoverage.ps1 -DomainRandomization -DomainCleanFraction 0 -DomainSources sensing,communications -ExperimentName forest_sensor_network
```

Available names are `localization`, `sensing`, `communications`, `motion`, `wind`, `map` and `battery`. Omit `-DomainSources` to enable all seven. In Python use `--domain_sources sensing,communications`. Keep the same seed and checkpoint for paired sensitivity tests. Map and start randomization deliberately change layout and start hashes, so compare those separately.

The Python entry points accept `--domain_randomization`, `--no-domain_randomization` and `--domain_clean_fraction 0.2`. Evaluation reads the recorded run settings when using `--match_run`. Override the fraction to zero for a fully disturbed test or turn randomization off for a clean comparison. For example, from the project root, substitute the actual run directory and checkpoint.

```powershell
.\.venv\Scripts\python.exe training/evaluate.py --godot_path "$env:USERPROFILE\Documents\godot.exe" --match_run "training/runs/YOUR_RUN" --model "training/runs/YOUR_RUN/best_model.zip" --scenarios forest --seeds 101 202 303 --episodes 1 --domain_randomization --domain_clean_fraction 0 --plots
```

The version identifies the randomized dynamics and observations. Resuming a checkpoint trained under a different version is rejected. An explicit `--domain_randomization` or `--no-domain_randomization` in evaluation authorizes the corresponding distribution shift while the remaining contract checks still apply.

For clean evaluation replace `--domain_randomization --domain_clean_fraction 0` with `--no-domain_randomization`. With estimated safety, keep randomization enabled and set `--domain_clean_fraction 1` for clean episodes. That safety mode requires the localization source and builds its own observed map in clean episodes too. Match seeds, checkpoint, safety mode, inference mode, limits and worker count when comparing. Randomized maps and starts differ from nominal ones, so use the recorded layout and start hashes to identify the actual trials. Fixed forest-suite results with randomization enabled describe a new distribution and cannot be paired as identical layouts with historical results.

## What changes

The implementation is `exploratory_v7` in [domain_randomization.gd](../scripts/domain_randomization.gd). All ranges are exploratory simulator units and require calibration before physical use. Draws use independent named streams keyed by the world seed and episode. Vehicle parameters stay fixed within an episode. Tick-based disturbances use simulation time. A clean episode uses the nominal model.

| Source | Current implementation |
| --- | --- |
| Localization | Per-vehicle position bias up to 0.18 world units per axis, shared frame error up to 0.04, smooth drift up to 0.06, bounded noise up to 0.025, and a new offset at a 600-tick reset. Pose fixes can drop with probability up to 0.06, arrive every one to three ticks and hold the previous estimate. Velocity has bounded noise up to 0.12 world units per second per axis. The policy receives consistent pose and relative peer estimates. |
| Sensing | Per-vehicle range multiplier 0.82–1.05, scan interval 1–3 physics ticks, mounting offset up to 0.035 world units per axis, cone field-of-view multiplier 0.92–1.08, missed-return probability up to 0.12 and false occupied returns up to 0.025. A false occupied return suppresses that free cell for 30 physics ticks. Existing static geometry occludes rays. The legacy spherical sensor has no heading-dependent field of view. |
| Communications | Peer state uses timestamped simulation snapshots, a 0–4 tick delay and up to 0.08 packet loss, with occasional eight-tick bursts. The central coverage map receives free-cell batches every two to six ticks, with delay and jitter, and retries lost batches. Arrival order can differ from capture order. Central frontier assignment and the coverage observation use this delayed map. |
| Motion | Per-vehicle speed multiplier 0.78–1.08, acceleration 1,500–3,500 world units per simulated second squared and 0–2 ticks of response delay. A simplified quadrotor model mixes four motor thrust commands, applies a 0.06-second first-order motor response and integrates attitude and angular velocity from the resulting moments. Tilt is limited to 0.65 radians and angular speed to 6 radians per second. Position and velocity feedback brake toward waypoints. The coordinator propagates the same thrust state for prediction and revalidates active paths. Simulated gravity is 0.75 times the vehicle acceleration parameter in world units. |
| Wind | A shared smooth, time- and position-dependent horizontal field modifies speed and energy cost. During waypoint motion, bounded lateral drift is simulated by the same step function used for coordinator predictions. A grid guard suppresses drift across unsafe edges. Stationkeeping is also affected by wind. Wind is an approximate displacement disturbance during flight and stationkeeping. |
| Map and starts | Forest count multiplier 0.75–1.25, height 0.85–1.10, width 0.85–1.15, clustered placement probability up to 0.65 and 0–3 low terrain patches. Starts use a separate seeded stream and variable minimum spacing. Grid extent is fixed per checkpoint and selected at launch. |
| Battery | Initial charge 0.85–1.00, per-vehicle drain multiplier 0.85–1.25, payload multiplier 0.95–1.12, temperature multiplier 0.95–1.10, additional moving, climbing, positive acceleration and headwind costs, and estimated charge bias up to 0.02. The 10% reserve flag is diagnostic. Existing depletion termination remains active. |

## Information and safety boundaries

The simulator scores verified discoveries and contacts using truth. The policy's coverage and frontier list use delivered discoveries during disturbed coverage episodes. The experimental estimated mode builds frontiers and action masks from the delivered occupancy map, treats unknown cells as unavailable, and uses estimated positions and received obstacle voxels. Its coverage observation divides the estimated free count by declared grid volume minus observed occupied cells. Unknown cells remain in the denominator, so this estimate can differ from verified coverage. Bounds and published no-fly zones are assumed known. The default joint coordinator uses true drone positions.

`-AdjacentSafety estimated` selects an experimental coordinator that uses localization and velocity estimates for drone pair predictions. It expands each drone's collision shapes by 0.34 world units (scaled up for stress) plus the maximum simulated travel distance for every tick of estimate age, and terminates the trial as safety infeasible when a localization estimate is older than three ticks. Domain randomization with localization enabled is required. Clean episodes use nominal positions. Independent simulated contact scoring still uses true motion. Estimated forecasts hold the current local wind measurement constant rather than reading future wind. The predictor assumes that the current per-vehicle motion parameters and wind measurement are known exactly. These assumptions and margins require platform calibration.

The sensor model suppresses some free-space observations and temporarily retains false occupied returns per vehicle. A missed visible obstacle return can insert a false free cell into the delayed estimated map for spherical, box and cone sensors. A later occupied observation corrects it, including when packets arrive out of order. False free cells never receive verified coverage or reward. The communication model covers peer state and central map delivery. The flight model uses four thrust states, a simplified motor mixer and an effective angular response in simulation units. It omits rotor RPM and electrical dynamics, calibrated inertia tensors, yaw control, aerodynamic drag and a platform flight controller. The safety forecast includes a bounded settling horizon of up to 3,600 physics ticks. Grid-edge interventions can still clip motion instantaneously and are counted. Moving obstacles and obstacle-aware assignment remain separate roadmap work. Physical reserve thresholds and recovery behavior require platform-specific review.

Set `-BatteryReserveAbortThreshold 0.1` to trigger a contingency when the estimated lower charge bound reaches 10%. The default zero disables it. With `-BatteryReserveMode abort` the episode ends immediately. With `-BatteryReserveMode return` and enforced joint safety, the affected drone attempts to return to its start using only observed free voxels while the other drones hold. It waits up to 120 ticks for map updates and reports completion, unreachable route, route rejection, position mismatch, depletion or timeout separately. Independent scoring checks the actual final position. With `-BatteryReserveMode land`, the affected drone first returns to its start cell, then approaches the bottom-layer cell at the same horizontal coordinates at 15% speed. The route must be observed free. Touchdown requires ten consecutive ticks within position, speed and tilt limits, after which simulated motors stop. The bottom cell center represents a virtual landing pad. Other drones hold. Return and landing terminate the episode, and independent scoring checks the final position. This does not model ground contact or physical landing gear.

During descent the planner can advance through observed free cells toward the pad and scan again when the complete route is unknown. A blocked or unobserved route can still prevent landing. Enable the simulated contingency with the following options alongside your usual training arguments.

```powershell
.\training\Start-ForestCoverage.ps1 -DomainRandomization -AdjacentSafety estimated -BatteryReserveAbortThreshold 0.1 -BatteryReserveMode land
```

With communications randomization and adjacent26 joint enforcement, requests spend one to four simulation ticks in transit and can be dropped. A pending request keeps the drone unavailable for another decision. The coordinator revalidates the original request when delivered, and late or dropped requests do not execute. Pending requests and counters clear on reset. Terminal information includes `timed_command_deliveries`, `timed_command_drops`, `timed_command_expirations`, lifecycle acknowledgment counts and the last acknowledgment with its episode and tick. Training and evaluation save these per drone in `command_acknowledgments`. States distinguish queued, received, accepted, started, completed, denied, expired, dropped and cancelled. Local lifecycle events are sent back over a simulated acknowledgment link with independent 1–4 tick delay and loss. Older reordered events cannot overwrite a newer acknowledgment, and packets from a previous episode are discarded. A new decision is blocked until a terminal acknowledgment for the outstanding command arrives. A lost acknowledgment releases the gate after an eight-tick grace period following local completion, denial, expiry or cancellation. A dropped outbound request has a bounded timeout. Timeout counts are recorded as `return_timeouts` in the acknowledgment records. This gate applies to adjacent26 with enforced or estimated joint safety and an active communications source. Simulated inference adds one to four ticks before transmission.

## Inspect evidence

Training writes `swarm_episodes.csv` in the run folder. Evaluation writes episode rows in its evaluation folder. `domain_episode_record` contains the version, seed, active flag and resolved vehicle and map parameters. `domain_diagnostics` contains position error, wrong-cell samples, maximum localization age, sensor returns, map send losses and peer age. `coverage_pct` is verified coverage and `estimated_coverage_pct` is the central estimate. The battery columns report the minimum remaining ratio and whether any drone crossed the diagnostic reserve. Recovery outcome, ticks and moves and motion safety interventions are recorded separately.

The per-episode seed is derived from the world seed and episode index. It reproduces the disturbance rules for the same simulator revision. Policy-dependent paths can change which cells are scanned and when. Save the settings, source revision, layout and start hashes with results. Run the same revision for paired tests.

## Verification and next calibration steps

Run `training/Test-Project.ps1` from PowerShell. The domain fixture checks nominal behavior, seeded draws, motion prediction, map delivery, bounds and energy. The Godot/Python integration check exercises the switch, binary masks, repeatable resets and terminal records. A short training smoke test can use `--timesteps 48 --n_steps 8 --ppo_preset small --device cpu --n_parallel 1` with the Python training command and the appropriate forest options. This verifies integration only.

1. Establish a clean frozen-policy reference and a disjoint held-out map set. Record completion, contacts, decisions, physics ticks, denials, true clearance and estimated coverage error.
2. Collect timestamped platform logs for localization, sensor returns, network delays, commanded and measured motion, wind and power. Confirm coordinate frames and units. Fit bounds and correlations on one set and validate on a separate set.
3. Fit measured profiles only after collecting independent traces. Use `--domain_sources` for current single-source and combination ablations. Evaluate one source at a time, then combinations such as stale maps during gusts and low charge during detours. Retain clean regression episodes.
4. Before hardware use, validate unseen hazards, independent sensing and safety, recovery routes, command expiry, response delays and operator intervention in independent simulation and secured bench tests. Establish acceptance limits and review failures. Zero simulated collisions cannot guarantee safe flight.

Peer ordering, peer state and extrapolated peer positions use the same delayed snapshot. When packets are lost, the last delivered peer state is retained without reverting to an older snapshot. At startup, the initial peer estimate is used until a packet is delivered. In trajectory mode, published peer plans are carried in the same delayed snapshot as peer state. Before a snapshot is available, plan slots remain empty.

Map publication uses a seeded per-vehicle period of two to six physics ticks. Map packets carry capture and delivery ticks and an episode session identifier. A seeded duplication process can enqueue a second copy. The receiver rejects packets from other sessions or future ticks. Each cell retains its own capture tick across retries. Updates older than 24 ticks or captured after publication are discarded. Capture order resolves conflicting occupancy updates. By default the central allocator uses the delivered map. Onboard mode selects frontiers locally.

## Severity sweeps

Use `--domain_severity` or `-DomainSeverity` from 0 to 1.5 to scale exploratory perturbations. Zero selects nominal dynamics. Discrete delays and scan intervals are rounded. The profiles are uncalibrated. See [paired sensitivity evaluation](domain_sensitivity.md) for the frozen-policy workflow.
With active communications randomization and enforced or estimated adjacent safety, command inference takes one to four simulated ticks before transmission. The latest command timeline records capture, inference start and finish, issue, receipt and lifecycle ticks in `command_acknowledgments`. Central arbitration runs on delivery by default. In onboard mode a missing peer update can force a local hold.


## Empirical profiles and stress

Severity above 1 selects an exploratory stress profile. The multiplier 1.5 is a deliberate simulation setting without measured support. Keep its results separate from the exploratory and nominal results.

For measured vehicle parameters, supply `--domain_profile_file PATH` with randomization enabled and severity 1. The JSON schema uses version 1, `calibration_source`, `validation_source`, `valid_from`, `valid_until`, `reference_frame`, `cadence`, `parameters` and `rows`. Each parameter specifies its unit, distribution, reference frame, cadence, correlations and validity. Each row contains a `vehicles` array of at least three synchronized dictionaries with the same declared scalar fields. Supported fields and simulator bounds are in [domain_profile.py](../training/domain_profile.py). A single row is sampled for the fleet to preserve correlations. Only declared fields are overridden. The profile hash is recorded with each episode.

Validate a supplied file with `python training/domain_profile.py PATH`. Validation checks structure and bounds. It cannot verify the measurements, fit quality, validity period or independence of the source traces. Review those separately before treating a profile as calibrated. No measured profile ships with the project.


Central frontier assignment uses delayed vehicle reports and sends assignments over a simulated link. Vehicles retain the latest delivered assignment for up to 24 ticks. During a partition the assignment expires. This is a centralized allocator with simulated links. The optional onboard mode bypasses the central allocator.


## Coverage and remaining validation

The physical mission should estimate coverage from time-stamped observed free and occupied cells, known mission boundaries and sensor confidence. Report unknown space and require a reviewed confidence threshold before declaring completion. The simulator independently scores eligible cells and records premature estimated completion ticks. The physical threshold still needs validation.

Select a forest family with `--domain_map_family forest`, `corridor` or `irregular` for family holdouts. Select a fixed extent per run with `--forest_extent compact` (24×24×24), `standard` (30×30×30, default), or `wide` (36×24×36). Extents use unit cells and are available on the forest map. Each vector is X, Y, Z in cells. The geometry record reports reachable volume, placement failures, candidate starts and a centerline width proxy. The proxy does not measure minimum clearance along every route.

The observation distance scale remains 30 world units. Changing extent can change the range of relative distances presented to a policy. Checkpoint validation requires the same grid size, cell size and distance scale. Train and evaluate each extent with matching settings. The simulator does not randomly resize a grid within an episode or a checkpoint contract.

## Onboard simulation and age observations

Use `-DomainRandomization -AdjacentSafety estimated -OnboardArbitration -ObservationAges` for the experimental local decision path. The Python equivalents are `--domain_randomization --adjacent_safety estimated --onboard_arbitration --observation_ages`. Include localization and communications. Each drone uses its own observed free cells, obstacle cells, coverage and nearest frontiers. The central allocator is bypassed. Missing peer packets or estimates older than three ticks block new moves and can interrupt flight. Clean episodes use immediate snapshots. Collision and mission scoring remain independent. Per-vehicle checks run in the same Godot process. They assume known vehicle geometry and speed limits and do not guarantee simultaneous plans are conflict-free.

Age inputs are optional for shared PPO and change the observation schema. See the [matched experiment](age_comparison.md). The default joint coordinator remains centralized. Training and evaluation preserve settings and reject incompatible observation shapes. V7 changes the wind clock, packet startup and forest placement. Use explicit distribution shifts for older checkpoints and retain their original executable for historical replay.

[Empirical profile fitting](empirical_profile_fitting.md) describes synchronized inputs and held-out comparisons. [Motion diagnostics](motion_diagnostics.md), [geometry](domain_physics.md) and [battery accounting](battery_reserves.md) describe what the episode records measure. The clearance diagnostic samples center-to-occupied-voxel distance every 30 ticks. It is not continuous surface clearance.

The forest launcher also accepts `-ForestExtent`, `-DomainMapFamily` and `-DomainProfileFile`. Set `-DomainMapFamily forest` during training to reserve corridor and irregular families for evaluation. Automatic family selection includes all three. No platform measurements or reviewed physical recovery criteria are supplied.

## Interactive HUD controls

Open Domain randomization and enable live overrides. Enabling or disabling overrides restarts the episode. Other source sliders range from 0 to 1.5. Wind specifies peak gust speed in m/s from 0 to 30. The live field varies between 60% and 100% of the selected speed and changes direction every four simulated seconds. The direction transition lasts half a second.

Navigator converts wind into world velocity using `world_units_per_meter`, default 1. Set this to match the scene scale. Flight speed and stationkeeping limits are in world units per second. The preview adds wind velocity to commanded air velocity. Hover correction is bounded by the stationkeeping limit. Grid boundaries and obstacles can block or redirect preview drift.

Map changes require restarting to regenerate obstacles and valid starts. Battery initial charge applies on restart. Interactive overrides affect rendered evaluation results. Headless training retains its configured settings and exploratory wind units.

The HUD Drone airspeed slider ranges from 0 to 25 m/s. Enable High speed (simulation) for commanded speeds up to 1000 m/s. Rendered training views start in high-speed mode at the historical 100 world units/s when the world scale is 1. Navigator converts the slider using world_units_per_meter. The physical wind preview compensates for wind within available airspeed; waypoint arrival is possible when the required velocity is within that limit. For faster training without changing flight dynamics, use the training launcher Speedup setting.


## Physical training settings

The forest launcher accepts `-WindMps` for peak wind in m/s and `-DroneAirspeedMps` for maximum commanded airspeed in m/s. The defaults are 5 m/s wind when wind randomization is enabled and 10 m/s airspeed. Wind varies from 60% to 100% of the peak. Evaluation restores these settings from the checkpoint contract. Older runs retain their recorded exploratory wind behavior when evaluated.

For example, use `-DomainRandomization -DomainSources wind -WindMps 10 -DroneAirspeedMps 15`. These settings assume one world unit per metre. The simplified flight model remains uncalibrated against physical drone data.
