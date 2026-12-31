# Paired domain sensitivity

See the [84-episode exploratory comparison](domain_sensitivity_results.md) for results and limitations.

Run from the project root using the training environment. Substitute the run, checkpoint and Godot executable paths.

```powershell
.\.venv\Scripts\python.exe training/domain_sensitivity.py --godot_path "$env:USERPROFILE\Documents\godot.exe" --match_run training/runs/YOUR_RUN --model training/runs/YOUR_RUN/best_model.zip --seeds 101 202 303 --episodes 1 --output training/runs/sensitivity_v1
```

The runner evaluates the same checkpoint and seeds for each profile. The default [profiles](../training/experiments/domain_sensitivity.json) include a reference, two severities per source, three interactions, two combined levels and stress. Supply `--profiles PATH` for a JSON list of objects with unique identifier names, severity in [0, 1.5], and optional source lists. The first profile must have zero severity. The output directory must be new.

Each evaluation retains its normal run directory and settings. The output contains logs, commands in `runs.json`, per-episode values and differences in `paired_episodes.csv`, and mean differences from the reference in `summary.json`. Check the layout and start match flags before interpreting paired differences. Map randomization can change layouts and starts, so those differences include changes in the environment. The summary separates all-episode differences from `paired_mean_differences`, which excludes differing or absent layout and start hashes. Use `--workers` for parallel profiles and `--port` to choose the first of one port per profile. Use `--max_episode_timesteps` to fix exposure across checkpoints. The interaction names describe selected sources. They do not guarantee that a detour, crossing or low reserve occurred.

The matched run's safety mode is retained unless `--adjacent_safety` overrides it for all profiles. Estimated safety requires localization in every profile. For a matched run using estimated safety, supply profiles that include localization, or explicitly select a compatible common safety mode. Record this choice when interpreting results. Zero severity remains a randomized-mode evaluation, so it preserves the estimated safety interface when selected.

These profiles are exploratory simulator settings. Use held-out seeds and calibrate severity against measured platform data before drawing deployment conclusions.
