# Adjacent26 version 2 pilot

The frozen checkpoint from forest_coverage_block_20261217_182729_3bce5f/best_model.zip was evaluated at 38,106,133 decisions. The pilot used three forest seeds, 9107270–9107272, a 12,000-tick cap, action repeat 1 and policy seed 19213. One Godot world was launched at a time for this pilot. No training was performed.

| Mode | Success | Mean final coverage | Mean ticks to 95% | Mean 80→95 ticks | Denied / valid |
|---|---:|---:|---:|---:|---:|
| Legacy deterministic | 2/3 | 93.47% | 6,671.5 (2/3) | 5,157 (2/3) | — |
| Legacy sampled | 3/3 | 95.02% | 2,779 (3/3) | 1,586.7 (3/3) | — |
| Enforce v2 deterministic | 2/3 | 87.56% | 5,702.5 (2/3) | 4,188 (2/3) | 22,029 / 68,618 |
| Enforce v2 sampled | 3/3 | 95.02% | 2,779 (3/3) | 1,586.7 (3/3) | 0 / 20,381 |

Success totals include every collision and timeout. Completion-time averages include only successful episodes. Enforced deterministic minus legacy deterministic completion time was −969 ticks across 2/3 pairs in which both completed. The remaining pair cannot have a completion-time difference because neither run succeeded.

On seed 9107272, legacy terminated on a teammate collision at tick 3,331 with 90.39% coverage. Enforce v2 timed out at tick 12,000 with 72.48% coverage. Its 22,026 denied requests included 12,316 with same-cell and center conflicts and 9,710 with only box conflicts when each denied move was added to the selected set. Cause counts can overlap. The raw simultaneous-request check recorded 9 box-only pair intervals. It checks a different set and has a different unit from the denied-request counts. The engine callback counter was zero before terminal capture for this trial, which does not establish that no later callbacks occurred.

All paired layout hashes, start hashes and checkpoint hashes matched. Effective settings matched within each seed apart from the selected safety mode and geometry version. A separate workflow added parallel forest-suite options to the Python evaluator during this pilot. The first legacy run used the earlier driver and the other runs used the updated driver with one worker. This pilot did not invoke the forest suite. The serial evaluation path and effective settings were checked for this comparison, but the Python driver was not byte-identical across all four invocations. Other Godot evaluations were active on separate ports during the pilot and were not interrupted.

The four source episode CSVs are in these ignored run directories:

- training/runs/evaluation/coverage_20261221_114146_5a7173
- training/runs/evaluation/coverage_20261221_115143_773c02
- training/runs/evaluation/coverage_20261221_115616_87cb3a
- training/runs/evaluation/coverage_20261221_122309_60da78

The paired summary is training/runs/evaluation/adjacent_v2_pending_20261221/summary.md. Use training/adjacent_pilot_report.py with those four episode CSVs to reproduce the pairing and completion summary. The diagnostic-only infeasible-stop trace field was added after the pilot with tracing off. It does not change policy execution.

The repeated fairness fixture restores the same positions between decisions. It checks that a request denied twice can outrank two younger requests in the production coordinator. The forced-wait fixture checks that the controlled wait and hold receive the same existing revisit shaping. These fixtures and the connected Godot/Python collision-versus-success check pass in Test-Project.ps1. The 100-map suite and a held-out final evaluation are separate from this pilot. Three maps do not establish generalization or learned cooperation.
