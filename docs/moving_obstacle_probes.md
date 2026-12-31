# Controlled moving-obstacle probes

The probe compares adjacent26 policy requests on matched, synthetic snapshots. A generic spherical StaticBody3D has a published linear velocity. For each seed the position, drone pose and other inputs are held fixed while velocity is crossing, receding or zero. The crossing passes the intended +X segment near its midpoint. The map has no generated obstacles or no-fly zones. The two other drones are parked far away.

## Run

From the repository root in PowerShell, generate probes in the ignored runs directory. Godot on Windows may launch without waiting, so the example waits for the process.

~~~powershell
$seeds = (9000001..9000032) -join ','
$p = Start-Process -FilePath (Get-Command godot).Source -ArgumentList @('--headless','--path','.','--script','res://training/tests/moving_obstacle_probes.gd','--log-file','.godot/probes.log','--',"output=training/runs/moving_probes_32.jsonl","seeds=$seeds") -WindowStyle Hidden -Wait -PassThru
Get-Content .godot/probes.log
.\.venv\Scripts\python.exe training/moving_obstacle_probe_eval.py --probes training/runs/moving_probes_32.jsonl --model PATH_TO_CHECKPOINT.zip --untrained-seed 123 --output training/runs/moving_probe_report.json
~~~

Supply multiple --model arguments for compatible checkpoints. Use checkpoints trained with adjacent26, matching raw observation schema and without observation normalization. The evaluator checks the action and observation shapes; matching shapes alone do not establish semantic compatibility. The reset-weight comparison uses a deterministic PyTorch parameter reset of each loaded architecture. Train normally with the adjacent26 workflow and moving obstacles enabled, keeping probe seeds out of training and selection. Check the recorded run settings for overlap.

## Interpretation and limits

The report compares raw deterministic requests with a fixed +X baseline and a production-clearance reference. It reports forecast unsafe fraction, forward displacement, safe forward fraction, hold fraction and action changes between matched crossing and receding cases. Forward progress is measured along +X, which is a probe convention and is not an explicit goal supplied to the policy.

The sphere starts 0.9–1.1 world units ahead and 2–3 units to either side. The fixture sets drone speed to one world unit per second. Crossing and receding speeds are approximately 4–6 units per second. This differs from forest launcher defaults and covers only one speed range. Only a sphere and linear velocities are tested; the probe does not cover boxes, acceleration, turns or multiple moving objects. The stationary condition has zero speed. The body does not physically move during the probe.

Forecast labels and the reference use the production clearance routine, which also supplies features to the policy. New probe files additionally contain an independent analytic closest-approach calculation for a spherical obstacle and a spherical drone envelope. This detects intersection under constant linear motion and is conservative for the actual drone box. No actions are executed and no safety filter is applied to the requested actions. The probe does not measure actual collisions, closed-loop performance, generalization to new map families or learned avoidance. Separate matched closed-loop trials with executed-motion collision measurements and representative held-out encounters are needed for those claims.

## Preliminary result

A 2,000-decision forest PPO run was probed on 32 held-out fixture seeds. Its requested action was predicted unsafe on 6 of 32 crossing snapshots, and no requested action changed between matched crossing and receding snapshots. The positive-X baseline was predicted unsafe in all 32 crossings and safe in all receding cases. The policy had no explicit positive-X mission goal, so forward progress is only a diagnostic. This checkpoint used a 0.86-unit collision margin while the probes use the corrected 0.89-unit margin. The observations therefore differ slightly from the checkpoint's training interface. The probe uses a drone speed of 1 unit per second, compared with 10 in the training launcher. These results do not demonstrate learned velocity-dependent avoidance.

A fresh 1,026-decision checkpoint trained with the 0.89-unit margin produced forecast-unsafe requests on 9 of 32 crossing snapshots. Its requested action changed in 1 of 32 matched crossing/receding pairs. A reset-weight comparison produced 6 unsafe requests and 5 changed actions. This short run provides no evidence of improved obstacle avoidance. The speed mismatch, single sphere, production-derived labels and absence of executed trajectories remain limitations.

Two later runs each collected about 8,200 decisions with the v6 observation scale and saved their exact initial policies. On the same 32 spherical crossing probes, the crossing-curriculum model's independently predicted contacts changed from 4 to 1 after training. The mixed-encounter model had 3 predicted contacts both before and after training. These are small, single-run comparisons and do not establish reliable learning or generalization. The held-out probe uses a drone speed of 1 unit per second, while training used 10. These are one-step spherical-envelope calculations, not observed collisions.

On one matched held-out crossing forest, the crossing-trained checkpoint had 19.18% coverage, 11 moving-obstacle proximity samples and a mean of 1 safety abort per drone. Its initial policy had 15.81% coverage, 36 samples and 6.67 aborts per drone. Random actions had 16.99% coverage, 15 samples and 5 aborts per drone. None reported a moving-obstacle contact. These exposure differences and one map do not establish causality. On one matched mixed forest the initial policy, final policy and random actions all had zero proximity samples. That trial cannot measure avoidance. Proximity is sampled, and generic boxes use their conservative bounding radius.

Two additional crossing-forest seeds brought this comparison to three matched maps. Mean coverage was 18.98% for the final policy, 16.74% for its exact initial policy and 16.50% for random actions. Total proximity samples were 37, 97 and 63 respectively. Mean safety aborts per drone per episode were 1.56, 5.00 and 3.11. No policy reported moving-obstacle contact. Different exposure and only three maps prevent attributing the differences to learned avoidance. Initial and final policies used the same seeded starts and layout within each map.

