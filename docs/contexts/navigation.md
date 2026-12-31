# Navigation

- `scripts/navigator.gd` → `predict_path`, `domain_motion_step`, `rotor_velocity_step`, `_fly_along_path`, `cancel_current_target`.
- `scripts/recovery_planner.gd` → recovery planning.
- `scripts/drone.gd` → drone state and battery.
- `scripts/ai_controller_3d.gd` → command dispatch and active safety checks.

Preserve physics-tick ordering, rotor state, acknowledgement timing and agreement between prediction and execution. Review [safety](safety.md) for guard changes.

Start with `rotor_dynamics`, `motion_diagnostics`, `recovery_execution`, `landing_recovery` and `estimated_safety`. See [domain physics](../domain_physics.md) and [battery reserves](../battery_reserves.md).
