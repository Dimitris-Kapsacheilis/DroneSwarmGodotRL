# Benchmark protocol

## Fixed forest coverage suite

The `forest_coverage_100_v2.json` suite contains 100 repeatable maps with no NFZ. It crosses five requested tree counts (8, 20, 35, 55, 80), five height ranges and four crown-width ranges. Positions and individual sizes are seeded. Placement rejects overlaps and can produce fewer trees than requested on crowded maps. Each profile repeats on reset. Training reserves seeds 8000000–8000099 and disallows the fixed profile option.

Compare trusted checkpoints with the same observation and action interfaces using one run's settings as the common evaluation configuration. Run from the repository root and replace the example paths.

```powershell
$godot = "$env:USERPROFILE\Documents\godot.exe"
$run = "training\runs\YOUR_RUN"
& .\.venv\Scripts\python.exe training\evaluate.py --godot_path $godot --match_run $run `
    --forest_suite --workers 4 --model "$run\best_model.zip" "training\runs\OTHER_RUN\best_model.zip"
```

The suite uses one episode per map, deterministic actions, zero NFZ, a 12,000 shared sync-tick cap and action repeat 1. Version 1 used a 6,000-tick cap; results from the two versions are not directly comparable. The reference run supplies the remaining simulation and reward settings. The suite allows different teammate penalty weights in training contracts and evaluates all models with the reference penalty. Other interface mismatches are rejected.

Results appear under `training/runs/evaluation/` in `forest_report.md`, `forest_profiles.csv`, `episodes.csv` and `forest_suite.json`. Ranking uses mean final coverage, with collision frequency as a tie-breaker. Paired layout and start hashes must match. Evaluation launches a Godot process for each map and checkpoint, so a full comparison can take substantial time. Use `--plots` to also record reward traces and plots, which increases output size.

`--workers` sets the number of concurrent headless forest trials; it defaults to 1. Each worker uses a consecutive port starting at `--port` (default 11008). Choose an available port range and a worker count suitable for the machine. Parallel runs do not support visualization, traces, or plots. For a diagnostic subset, pass `--forest_profiles 0 1 2 3`; its report covers only those profiles and is not a full-suite result. Each checkpoint is evaluated on every selected map.

### Boustrophedon coverage reference

The reference divides horizontal sweep lanes among drones and alternates direction across 3D layers. It uses local adjacent26 availability and remembers observed clear edges to navigate around obstacles. After the sweep it targets observed uncovered frontiers and searches unvisited cells when no frontier is available. It continues until the simulator ends the episode. It has no full obstacle map and no guarantee of complete coverage. Lane spacing uses the configured sensor radius. The reference requires a coverage run with adjacent26 actions.

Compare it with sampled PPO on the same maps from the repository root.

```powershell
$run = 'training/runs/forest_coverage_block_20261217_182729_3bce5f'
$godot = "$env:USERPROFILE\Documents\godot.exe"
& .\.venv\Scripts\python.exe training/evaluate.py --godot_path $godot --match_run $run `
  --forest_suite --workers 4 --model "$run/best_model.zip" --stochastic --compare_boustrophedon
```

To watch the sweep on a selected map, use one worker and normal speed.

```powershell
& .\.venv\Scripts\python.exe training/evaluate.py --godot_path $godot --match_run $run `
  --forest_suite --forest_profiles 10 --boustrophedon --viz --speedup 1
```

The evaluator writes the same episode CSV, coverage report and forest report used for PPO. The reference is deterministic and does not require a checkpoint.

These are reserved seeds for future training. Earlier runs have not been audited for seed overlap. Repeated checkpoint selection against this suite makes it a validation set; use a separate unseen set for a final generalization claim.

The version 1 manifests in `training/experiments/` are drafts. Their final seeds still need a history review. No performance claim has been established.

## Run selection

Train on the standard map with independent seeds 1, 2 and 3. The pilot budget is 50,000 drone decisions per run. Rollouts can overshoot the requested budget. Use periodic snapshots and the final checkpoint. Keep the run directories intact.

```powershell
& .\training\Start-Patrol.ps1 -Device cpu -Seed 1 -Steps 50000
& .\training\Test-Patrol.ps1 -Run RUN_NAME -Checkpoints CHECKPOINT_A.zip,CHECKPOINT_B.zip `
    -Manifest training\experiments\patrol_v1.json -Split selection -CompareIdle -CompareRandom
```

For coverage, use `training/train_sb3.py` with `--mission coverage --action_mode trajectory --macro_actions`, then evaluate with `--match_run RUN_DIRECTORY --manifest training/experiments/coverage_v1.json --split selection --model CHECKPOINT`. Supply `--godot_path` for the Godot executable. Run from the repository root with the project Python.

Each policy runs in a fresh process for each scenario and seed. The evaluator checks the layout and start hashes before pairing results. The idle reference uses zero local offsets because trajectory tokens have no hold action. Use `-CompareHeuristic` for the observation-only trajectory reference. The scripted sweep requires discrete or bounded routes.

Selection uses standard-map window heat for patrol or success rate for coverage, then fewer failures and earlier decision count. Freeze a complete selection result after reviewing prior use of the final seeds. Replace any previously explored final seeds in a new draft before selection and freezing.

```powershell
& .\.venv\Scripts\python.exe training\freeze_benchmark.py `
    --manifest training\experiments\patrol_v1.json --episodes SELECTION_DIR\episodes.csv `
    --output FROZEN_MANIFEST.json --reviewed-final-seed-history
& .\training\Test-Patrol.ps1 -Run RUN_NAME -Checkpoints SELECTED_CHECKPOINT.zip `
    -Manifest FROZEN_MANIFEST.json -Split final -CompareIdle -CompareRandom
```

The final command checks the selected checkpoint hash. The review flag records the operator's assertion about seed history. Keep sampled and deterministic experiments in separate manifests. Compare training runs separately and retain negative results.

## Records and limits

Training writes `contract.json` and `checkpoint_index.json` beside `parameters.txt`. The contract records the simulator settings, source digest, engine binary hash and parent checkpoint hash. The index records successful saves, file and normalization hashes, actual decisions and the SB3 PPO update counter. A repeatedly replaced best checkpoint has one current index entry.

Evaluation writes episode rows, summaries and a mission report under `training/runs/evaluation/`. Rows include checkpoint identity, inference mode, layout and start hashes. Coordinates in layout hashes are quantized to 0.0001 world units. The hash includes collision geometry, transforms, blocked cells and canonical NFZ rings. The start hash adds ordered drone positions and sensor headings. Moving obstacles can subsequently diverge.

The isolated NFZ random stream changes seeded layouts from older runs. Checkpoint replay without a versioned contract requires `-LegacyContract` or `--legacy_contract` and is excluded from manifest benchmarks. Rendered replay may change simulation speed and therefore is unsuitable for matched timing claims. A versioned contract rejects changes in observation semantics, action encoding, mission and other interface fields.

The proposed 5,400-tick patrol window is 90 simulated seconds at the current settings. It exceeds the default 12-second revisit gap and does not cover the full 300-second heat decay. Smoke runs check integration only. Full pilot and held-out comparisons remain outstanding.

## Graph experiments

Use `--policy_arch graph`, `flat` or `no_messages` with `training/train_sb3.py` and trajectory actions. These options share the graph observation schema. `shared` retains the original observation schema. Set `--drone_count` to 1–6 before launch. The roster stays fixed for the environment lifetime.

~~~powershell
& .\.venv\Scripts\python.exe training\train_sb3.py --godot_path $godot --device cpu `
    --mission patrol --scenario standard --action_mode trajectory --macro_actions `
    --policy_arch graph --drone_count 3 --timesteps 50000
~~~

Replay with `Test-Patrol.ps1 -Run RUN_NAME`. Compare graph, flat and disabled-message controls with matched settings and decision budgets. Separate transfer tests from size-specific training. Training records parameter count, wall time and process memory. Evaluation records inference time per decision and process memory.

Short CPU train/replay checks passed for graph rosters of 1, 2, 3, 4 and 6. Matched full-length comparisons and transfer results remain pending.

### Adjacent26 coverage diagnostics

Run a serial matched comparison from the repository root. The commands use the same checkpoint and world seeds, with independent policy sampling seed 19213. The 12,000-tick cap is separate from the fixed 6,000-tick suite.

```powershell
$run = 'training/runs/forest_coverage_block_20261217_182729_3bce5f'
$godot = "$env:USERPROFILE\Documents\godot.exe"
foreach ($safety in @('legacy','enforce')) {
    foreach ($inference in @('deterministic','sampled')) {
        $sampling = @()
        if ($inference -eq 'sampled') { $sampling = @('--stochastic') }
        & .\.venv\Scripts\python.exe training/evaluate.py --godot_path $godot --match_run $run `
          --model "$run/best_model.zip" --adjacent_safety $safety --scenarios forest `
          --seeds 9107270 9107271 9107272 --episodes 1 --max_episode_timesteps 12000 `
          --policy_seed 19213 --port 49237 @sampling
        if ($LASTEXITCODE -ne 0) { throw 'Evaluation failed' }
    }
}
```

Use `--joint_trace_limit 100` to capture up to 100 joint decisions per episode in the new evaluation directory. Timing columns use team discovery counts, and unreached thresholds remain blank. Compare layout and start hashes across output files before pairing separate runs. Collisions and timeouts remain in success denominators. Compare completion times only for pairs where both completed and report that denominator. These are frozen-policy diagnostics and do not establish learning under the changed dynamics.

#### Verified targeted result

The deterministic checkpoint at 38,106,133 decisions was evaluated on forest seed 9107272 with a 12,000-tick cap. Layout and start hashes matched.

| Mode | Outcome | Coverage | First 80% | First 95% |
|---|---|---:|---:|---:|
| Legacy | Teammate collision at tick 3,331 | 90.39% | 1,123 | — |
| Enforce | Timeout at tick 12,000 | 72.48% | — | — |

Enforcement recorded 11,015 raw conflicting decisions, 11,019 predicted box conflicts, 13,868 selected moves and 22,026 denied moves out of 35,894 valid requests. No safety infeasibility was recorded. The legacy event was a same-cell collision between drones 1 and 2. Neither run completed, so the paired completion denominator is 0/1 and the 80→95 duration difference is unavailable.

Results are in the ignored evaluation directories `coverage_20261218_193449_ea29ad` and `coverage_20261218_192346_46199f`. The latter preceded a refinement to infeasible-stop handling that did not occur in this trial. The three-seed pilot results follow.

#### Three-seed pilot

The serial pilot completed for both inference modes and both safety modes using policy seed 19213. All layout, start and checkpoint hashes matched across the four runs.

| Mode | Success | Mean final coverage | Mean 80→95 ticks |
|---|---:|---:|---:|
| Legacy deterministic | 2/3 | 93.47% | 5,157 (2/3) |
| Legacy sampled | 3/3 | 95.02% | 1,587 (3/3) |
| Enforce deterministic | 2/3 | 87.56% | 4,188 (2/3) |
| Enforce sampled | 3/3 | 95.02% | 1,587 (3/3) |

Enforcement denied 22,029 of 68,618 valid deterministic requests and zero of 20,381 sampled requests. The deterministic completion-time difference between enforcement and legacy was −969 ticks across the two jointly successful pairs. This excludes the timed-out/colliding pair and cannot establish an overall speedup. The sampled paths completed identically in all three pairs.

The four episode CSVs are in `coverage_20261218_193731_695180`, `coverage_20261218_194547_3bc65a`, `coverage_20261218_194939_302ec6` and `coverage_20261218_200704_d0dbdf` under the ignored evaluation directory. `training/adjacent_pilot_report.py` validates and summarizes them. The pilot measures frozen-policy behavior only. Three maps do not establish generalization.


#### Timing audit

Coverage throughput now measures the interval between the first and final sampled discovery counts and accounts for action repeat. Earlier reports used the whole episode duration while omitting discoveries before the first sample, so their throughput values are biased. Threshold times and completion outcomes are unaffected. The predictor uses each drone's own speed when evaluating joint paths. Shadow mode preserves enforcement-only denial streaks.

#### Corrected three-seed rerun

The four matched serial evaluations were repeated after the prediction and throughput corrections. Layout, starting-state and checkpoint hashes matched for every pair. Deterministic legacy and enforce each succeeded on 2/3 maps. Sampled legacy and enforce each succeeded on 3/3 maps. Mean final coverage was 93.47%, 87.56%, 95.02% and 95.02%, respectively. The enforced deterministic runs denied 22,029 of 68,618 valid requests. Enforced sampled runs denied none of 20,381.

The deterministic enforcement-minus-legacy completion difference was −969 ticks for the 2/3 pairs where both completed. The third pair ended in a legacy collision and an enforced timeout, so it is excluded from that completion-time difference and included in success rates. The sampled difference was zero across 3/3 pairs. The pilot summary is in the ignored directory `training/runs/evaluation/adjacent_audit_20261221/summary.md`. The final enforced sampled seed was restarted in a fresh directory after the original evaluation was interrupted.
