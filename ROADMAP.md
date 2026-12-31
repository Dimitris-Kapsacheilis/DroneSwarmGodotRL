# Project roadmap

The [December 2026 detailed roadmap](docs/archive/roadmap_20261224.md) preserves the baseline tables, implementation proposals, evidence limits and review prompt. Consult individual sections when working on the corresponding milestone. Historical statements describe the state recorded at archiving and should be checked against current code and tests.

## Priorities

| Stage | Status and next evidence |
| --- | --- |
| [1. Baseline and interface](docs/archive/roadmap_20261224.md#1-baseline-and-interface) | Static forest comparison exists. Preserve checkpoint contracts and freeze reproducible scenario records. |
| [2. Moving obstacles](docs/archive/roadmap_20261224.md#2-moving-obstacles-in-godot) | Scripted movers, swept checks and wildlife fixtures exist. Expand independent contact and near-miss validation. |
| [3. Learning with movers](docs/archive/roadmap_20261224.md#3-learning-with-moving-obstacles) | Smoke runs and limited probes exist. Verify requests and closed-loop avoidance on exposed held-out encounters before claiming learning. |
| [4. Domain randomization](docs/archive/roadmap_20261224.md#4-domain-randomization) | Seven exploratory sources and sensitivity tooling exist. Obtain measured profiles and validate longer paired trials. |
| [5. Frontier assignment](docs/archive/roadmap_20261224.md#5-obstacle-aware-frontier-assignment) | Greedy coordination exists. Compare route-aware assignment with matched costs and safety rules. |
| [6. Evaluation and selection](docs/archive/roadmap_20261224.md#6-evaluation-and-model-selection) | Lock protocols and holdouts, compare independent training seeds, and report failures, exposure, interventions and time to 95% coverage. |
| [7. Sim-to-real](docs/archive/roadmap_20261224.md#7-sim-to-real-validation) | AirSim currently mirrors poses. Independent dynamics, platform calibration, fault testing and reviewed physical validation remain open. |

Keep static references usable and new capabilities opt-in. Track evidence before promoting a milestone. The [detailed roadmap](docs/archive/roadmap_20261224.md#other-project-work) also records patrol, Graph MARL, following and formation work.

## Evidence and limits

The [forest v2 suite](training/experiments/forest_coverage_100_v2.json) recorded 500/500 sampled completions for one coordinated checkpoint across five policy seeds, with zero recorded collisions. Deterministic evaluation reached 81/100. These repeated trials share maps and a trained model. The static sweep remains a useful reference. Settings and limits differ across historical configurations.

[Moving wildlife](docs/moving_wildlife.md), [avoidance results](docs/wildlife_avoidance_results.md), and [domain sensitivity](docs/domain_sensitivity_results.md) document simulation checks and limitations. Short runs and low exposure do not establish learned avoidance, robustness or real-world safety.

Keep generated evidence under ignored run directories. Record checkpoint hashes, effective settings, scenario identities and all failures with evaluations.
