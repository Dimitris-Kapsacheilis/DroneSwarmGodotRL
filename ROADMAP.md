# Project roadmap

This roadmap is inferred from the current source and documentation. Priorities are proposed, with no dates or performance targets yet committed.

## Current direction

The project is moving toward a reproducible Godot/Python testbed for drone swarm multi-agent reinforcement learning (MARL). The long-term learning goal is Graph MARL, where a graph represents drones and their relationships for policy learning. The current shared PPO workflow is a foundation for that work. Patrol is the main training workflow, with coverage retained as a separate mission. The current trajectory interface proposes a rolling sequence, commits a short prefix, and replans after each voxel move.

## End goal

Deploy validated swarm policies on real drones. The intended final simulation integration is the AirSim bridge, followed by hardware integration and staged real-world validation. The existing bridge supports simulation mirroring and map inspection. Deployment readiness and real-drone support remain future work.

## Immediate focus

Establish a reproducible three-drone PPO patrol benchmark before the main Graph MARL comparison. Recent smoke runs used 12–160 training decisions, and several evaluations lasted only 0.1–0.3 simulated seconds. Those runs check plumbing and cannot establish sustained patrol or qualifying revisits, which require a 12-second gap by default.

- Verify simulator and RL contracts with the regression suite and checkpoint replay.
- Evaluate with episodes long enough to measure revisits, using matched maps, seeds, and settings for PPO, idle, random, and a scripted patrol where supported.
- Compare checkpoints over training using full-window heat, cold time, revisits, survival, and rejection counts. Reserve separate seeds for final reporting.
- Inspect whether drones spread out, revisit areas, and improve together on unseen maps. Record results before choosing the next architecture experiment.

Begin Graph MARL design alongside benchmarking. Once the baseline is usable, compare graph policies across missions and swarm sizes. Defer extensive visualization work, hardware integration, and broad hyperparameter sweeps until the benchmark identifies a need.

## Priorities

1. **Validate the current learning workflow.** Run the regression suite and a fresh trajectory smoke run. Check observation and action contracts, retained commitments, episode boundaries, and checkpoint replay. The current interface requires fresh checkpoints for training.
2. **Establish mission benchmarks.** Measure patrol and coverage on held-out scenarios. Compare checkpoints with supported baselines using matched seeds and settings. Track mission outcomes, failures, and action rejection. Reserve separate seeds for final reporting.
3. **Develop Graph MARL.** Design graph observations for drones and their relationships, evaluate graph-based policies against the shared PPO baseline, and test across swarm sizes and mission types.
4. **Expand the mission set.** Add target following and drone formations alongside patrol and area coverage. Define observations, rewards, success criteria, and tests for each mission.
5. **Validate in AirSim.** Extend and verify the AirSim bridge as the final simulation integration stage. Check that policy inputs, commands, timing, and reported state agree across the simulation and bridge. Maintain sandbox controls and visual inspection tools.
6. **Prepare real-drone deployment.** Define the hardware interface and safety requirements, including operating limits, loss-of-link behavior, and emergency intervention. Plan staged validation with appropriate oversight before any real-world deployment.
7. **Maintain reproducibility.** Keep launch settings, versions, metrics and checkpoints together. Document interface changes and use fresh exports when testing packaged builds.

## Evidence of progress

### Implementation status

- **Contract and provenance** — implemented versioned simulator contracts, checkpoint indexing, isolated NFZ seeding and reset hashes. Headless regression and a CPU smoke train/replay passed on Godot 4.3. See [benchmark protocol](docs/benchmark_protocol.md).
- **Benchmarking** — implemented draft manifests, keyed pairing, selection and coverage reporting. An eight-tick two-scenario, two-seed smoke produced 16 rows for two checkpoints and two references. Full-length pilot, seed-history review and held-out evaluation remain pending.
- **Graph policies** — implemented opt-in one-hop features and fixed rosters. CPU smoke training and replay passed for sizes 1, 2, 3, 4 and 6. Matched comparisons remain pending.
- **Following and formation** — implemented seeded simulation routes, scoring, observations and reference replay. Deterministic fixtures, short CPU training and full-length single-seed replay passed. These runs do not establish policy performance. Full matched comparisons remain pending. See [route missions](docs/route_missions.md).
- **AirSim** — extended optional mirror context and local trace recording. A mock bridge passed. Independent dynamics and live parity remain pending.
- **Hardware readiness** — proposed review gates and offline trace rejection checks are documented in [deployment readiness](docs/deployment_readiness.md). Platform-specific and physical validation remain pending.

- Regression checks pass for Python, Godot, and the bridge.
- A fresh trajectory checkpoint can train and replay with matching settings.
- Held-out reports show paired comparisons and clearly separate survival, heat, and revisit results.
- Documentation reflects the active interface and identifies incompatible older checkpoints.
- Target-following and formation benchmarks are defined and tested as they are implemented.
- Graph MARL results are compared with the existing baseline across missions and swarm sizes.
- AirSim integration and hardware safety validation provide evidence for deployment readiness.

These are proposed milestones. Current performance against the baselines has not been established by this roadmap.

### Adjacent26 safety validation

Joint swept geometry and opt-in arbitration are implemented for the local three-drone coverage workflow. The boundary swap fixture covers legacy, shadow and enforced execution with permuted order. Continue matched frozen-policy trials to quantify intervention frequency and completion changes before considering new training or Graph MARL. Real-world safety and AirSim validation remain open.
