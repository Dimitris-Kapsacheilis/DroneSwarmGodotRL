# Exploratory forest sensitivity results

The largest loss already appears with motion at half severity. Motion changes the time needed to execute a waypoint. At this short horizon a drone can spend most of a trial on its first action. Longer trials are needed to distinguish slow movement from poor decisions.

Each policy ran 21 profiles on forest seeds 101 and 202, one deterministic episode per seed, with adjacent26 macro actions and legacy safety. The limit was 600 physics ticks (10 simulated seconds). Layout, starts and domain draws matched across policies for all 42 comparisons. The match column compares each profile with its own clean reference. When maps differ the change includes geometry and starts.

Coverage is the mean verified percentage across two episodes. Hits count episodes with teammate contact. None of the 84 episodes reached 95% or depleted a battery. The frozen policy had 39 timeouts and the randomized policy had 42. Profile names describe enabled disturbances. The runs do not establish that a crossing, braking maneuver or reserve detour occurred.

| Profile | Clean matches | Frozen coverage % | Randomized coverage % | Frozen hits | Randomized hits |
|---|---:|---:|---:|---:|---:|
| reference | 2/2 | 57.81 | 9.70 | 0 | 0 |
| localization_1 | 2/2 | 46.18 | 9.10 | 1 | 0 |
| localization_2 | 2/2 | 52.80 | 10.01 | 1 | 0 |
| sensing_1 | 2/2 | 47.00 | 8.36 | 0 | 0 |
| sensing_2 | 2/2 | 60.04 | 7.91 | 0 | 0 |
| communications_1 | 2/2 | 61.42 | 9.78 | 0 | 0 |
| communications_2 | 2/2 | 51.37 | 10.26 | 0 | 0 |
| motion_1 | 2/2 | 1.85 | 2.09 | 0 | 0 |
| motion_2 | 2/2 | 1.85 | 2.09 | 0 | 0 |
| wind_1 | 2/2 | 65.62 | 9.68 | 0 | 0 |
| wind_2 | 2/2 | 61.02 | 9.64 | 0 | 0 |
| map_1 | 0/2 | 59.34 | 7.80 | 0 | 0 |
| map_2 | 0/2 | 47.88 | 10.66 | 1 | 0 |
| battery_1 | 2/2 | 55.77 | 9.69 | 0 | 0 |
| battery_2 | 2/2 | 58.13 | 9.69 | 0 | 0 |
| gust_braking | 2/2 | 1.82 | 2.14 | 0 | 0 |
| stale_tracks | 2/2 | 46.15 | 8.39 | 0 | 0 |
| reserve_detour | 0/2 | 44.76 | 10.53 | 0 | 0 |
| half | 0/2 | 1.99 | 2.08 | 0 | 0 |
| full | 0/2 | 1.65 | 1.84 | 0 | 0 |
| stress | 0/2 | 1.78 | 1.78 | 0 | 0 |

## Changed layouts

Density is the percentage of nonfree cells. Width is the mean free span across the centerline one cell above the floor in world units. It is a proxy for passage width. Unplaced trees count individual placement failures even if the layout was usable.

| Profile | Seed | Family | Density % | Width | Unplaced trees | Generation failed | Frozen % | Randomized % |
|---|---:|---|---:|---:|---:|---|---:|---:|
| map_1 | 101 | corridor | 29.0 | 16.70 | 34 | False | 59.03 | 6.84 |
| map_1 | 202 | forest | 32.0 | 11.77 | 9 | False | 59.64 | 8.76 |
| map_2 | 101 | corridor | 25.6 | 12.30 | 31 | False | 31.70 | 7.16 |
| map_2 | 202 | forest | 29.3 | 11.63 | 10 | False | 64.07 | 14.17 |
| reserve_detour | 101 | corridor | 25.6 | 12.30 | 31 | False | 31.68 | 7.16 |
| reserve_detour | 202 | forest | 29.3 | 11.63 | 10 | False | 57.84 | 13.91 |
| half | 101 | corridor | 29.0 | 16.70 | 34 | False | 2.04 | 1.79 |
| half | 202 | forest | 32.0 | 11.77 | 9 | False | 1.94 | 2.37 |
| full | 101 | corridor | 25.6 | 12.30 | 31 | False | 1.62 | 1.64 |
| full | 202 | forest | 29.3 | 11.63 | 10 | False | 1.67 | 2.04 |
| stress | 101 | corridor | 25.9 | 13.97 | 32 | False | 1.64 | 1.52 |
| stress | 202 | forest | 27.4 | 14.47 | 2 | False | 1.92 | 2.03 |

## Scope and reproduction

Follow the [runner instructions](domain_sensitivity.md) with the default profile list, seeds 101 and 202, one episode and `--max_episode_timesteps 600`. Local run directories under `training/runs/` contain the commands, individual episodes and summaries.

- `sensitivity_frozen_v7` used `forest_coverage_block_20261217_182729_3bce5f/best_model.zip`.
- `sensitivity_randomized_v7` used `sensitivity_randomized_v6_20261223_115648_56fe4f/final_model.zip`.

Both checkpoints were explicitly evaluated under v7 before the final map timestamp checks. The randomized checkpoint received only 3,074 decisions. Training budgets differed, so these results cannot establish a benefit from randomized training. The stress row extrapolates simulator ranges. It has no hardware calibration. The [age-input comparison](age_comparison.md) used a separate matched training setup.
