# Missions and rewards

- `scripts/grid_manager.gd` → sensor sampling, discovery credit, coverage and patrol heat.
- `scripts/missions/route_mission.gd` → following and formation state and credit.
- `scripts/drone_rewards.gd` → mission reward, time costs and failure penalties.
- `scripts/drone_episode_metrics.gd` → terminal reporting.
- `scripts/swarm_controller.gd` → shared episode lifecycle.

Preserve per-drone credit consumption, shared termination and reward timing. Check observation implications when changing mission state.

Start with `coverage_time_reward`, `frontier_credit`, `individual_penalties` and `route_missions`. For sensor changes add `sensor_occlusion`.
