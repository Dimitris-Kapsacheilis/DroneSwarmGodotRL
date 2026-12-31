# Wildlife avoidance validation

The normal safety observation now prioritizes nearby wildlife within 8 units in the existing obstacle slots. Wildlife-enabled checkpoints use the v3 schema and require retraining. Evaluation records wildlife hits, proximity samples within 2 units, and minimum sampled clearance. A clearance of -1 means no wildlife was sampled within 8 units.

## December 2026 check

A CPU PPO smoke run collected 8,194 agent decisions with moving obstacles enabled. Its final checkpoint was evaluated against a random policy on three matched held-out seeds (9000001–9000003), with 1,200 ticks per episode.

| Policy | Mean coverage | Wildlife hits | Proximity samples |
| --- | ---: | ---: | ---: |
| PPO | 14.42% | 0 | 0 |
| Random | 15.76% | 0 | 0 |

These episodes provide insufficient wildlife encounters to establish learned avoidance. The deterministic wildlife test verifies observation visibility, rejection of an occupied move, and contact reporting. A controlled crossing-encounter benchmark and longer training with held-out encounters are needed to measure learning independently of the safety filter.

The project regression run passed 65 Python tests and the targeted wildlife checks. It stopped at the existing domain randomization test, which reports disagreement between idle prediction and execution and unbounded stationkeeping. Full system validation remains incomplete.

The checkpoint and raw evaluation are in the ignored training output directory, under `runs/wildlife_avoidance_check_20261224_175603_cc5a25` and `runs/evaluation/coverage_20261224_180840_cadeb4` respectively.
