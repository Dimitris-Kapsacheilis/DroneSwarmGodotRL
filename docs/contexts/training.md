# Training and evaluation

- `training/train_sb3.py` → training entry point and PPO setup.
- `training/training_options.py` → CLI and defaults.
- `training/training_environment.py` → simulator launch and environment wrappers.
- `training/macro_ppo.py` → decision timing and return handling.
- `training/contracts.py`, `training/checkpoints.py` → compatibility and checkpoint handling.
- `training/evaluate.py` → evaluation scenarios and aggregation.

Use the PowerShell launchers for standard runs. Keep effective settings and checkpoints together. Match action mode, timing, normalization and observation contracts in evaluation.

Start with `test_contracts.py` and the relevant Python tests in `training/tests/`. Use `training/check_env.py` for simulator integration. See [training setup](../training_setup.md).
