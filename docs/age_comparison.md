# Observation age comparison

A short integration comparison used shared PPO, forest coverage, adjacent26, legacy safety, CPU, communications randomization at severity 1 with no clean episodes. Both runs used seed 42, 1,536 agent transitions, 512-step rollouts, 256-tick episode caps and speedup 20. The only intended policy input change was observation ages (138 versus 142 values).

## Held-out evaluation

Deterministic final checkpoints were evaluated on seeds 901 and 902, one episode each, with the same settings. Coverage is verified coverage.

| Input | Seed 901 | Seed 902 | Mean coverage | Teammate collisions |
| --- | ---: | ---: | ---: | ---: |
| Without ages | 5.62% | 7.26% | 6.44% | 2/2 |
| With ages | 12.62% | 13.36% | 12.99% | 0/2 |

Without ages episodes ended at ticks 68 and 98 due to teammate collisions. With ages both reached the 256-tick limit, with only 19.8% and 19.4% moves started. This may reflect conservative behavior. Neither variant completed coverage. A single training seed and two short evaluation episodes cannot establish a learning or safety benefit. Repeat across training seeds and longer episodes, measuring movement and coverage alongside collisions.

Runs and evaluation outputs are in ignored `training/runs/` directories. Training used `training/train_sb3.py` with `--domain_randomization --domain_sources communications --domain_clean_fraction 0 --scenario forest --mission coverage --action_mode adjacent26 --device cpu --seed 42 --speedup 20 --timesteps 1536 --n_steps 512 --max_episode_timesteps 256`, adding `--observation_ages` for the age variant. Evaluation used `training/evaluate.py` with each run's final checkpoint, `--seeds 901 902 --episodes 1 --speedup 20`, matching the saved run settings.
