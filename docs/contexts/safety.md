# Safety

- `scripts/drone_safety.gd` → `required_clearance`, `_evaluate_dynamic_clearance`.
- `scripts/ai_controller_3d.gd` → active danger checks, trajectory acceptance and cache lifecycle.
- `scripts/ObstacleTag.gd` → obstacle motion estimates.
- `scripts/grid_manager.gd` → strict occupancy and policy traces.
- `scripts/navigator.gd` → predicted motion and execution guards.

Keep truth and estimated-policy paths distinct. Check forecast timing, moving hazards, hold behavior and cache invalidation together. Safety filters provide simulation safeguards with documented limits.

Start with `moving_clearance`, `estimated_safety`, `avoidance` and `moving_box_crossing`. See [moving safety forecasts](../moving_safety_forecasts.md) for limitations.
