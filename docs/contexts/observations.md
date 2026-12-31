# Observations

Start with [the RL interface](../rl_interface.md) for the active layout.

- `scripts/drone_observations.gd` → `get_obs` builds the feature vector.
- `scripts/ai_controller_3d.gd` → `get_expected_observation_size`, action configuration and observation settings.
- `scripts/domain_randomization.gd` → estimated sensor and domain inputs.
- `training/contracts.py` → Python-side checkpoint contract.

Preserve feature order, normalization, dimensions and sampling timing. Changes can invalidate checkpoints even when the shape is unchanged.

Start checks with `observation_ages`, `sensor_occlusion`, `onboard_partition` and `controller_learning` in `training/tests/`. Run `test_contracts.py` through Python unittest when changing the contract.

For clearance features, also read the [safety guide](safety.md).
