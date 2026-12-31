import argparse
import math

ACTION_METRICS = (
    "busy_action_pct", "rejected_moves", "safety_aborts", "hold_action_pct",
    "started_move_pct", "static_rejections", "dynamic_rejections",
)
METRIC_NAMES = (
    "hit_wildlife", "wildlife_proximity_samples", "wildlife_min_clearance",
    "hit_moving_obstacle", "moving_obstacle_proximity_samples", "moving_obstacle_min_clearance",
    "coverage_pct",
    "is_success",
    "hit_obstacle",
    "hit_nfz",
    "hit_teammate",
    "battery_depleted", "battery_reserve_abort",
    "battery_min_ratio", "battery_reserve_breached", "estimated_coverage_pct",
    "patrol_heat_pct",
    "patrol_mean_heat_pct",
    "episode_timesteps",
    "patrol_mean_cold_pct",
    *ACTION_METRICS,
    "patrol_heat_score",
    "simulated_seconds",
    "policy_decisions",
    "drone_id",
    "drone_distance",
    "started_moves",
    "busy_actions",
    "hold_actions",
    "patrol_team_heat_gain",
    "patrol_drone_heat_gain",
    "patrol_revisit_events",
    "patrol_revisited_pct",
    "contact_fraction", "distance_error", "longest_loss", "reacquisition_seconds",
    "formation_rms", "formation_worst", "formation_time", "minimum_separation",
)
MONITOR_FIELDS = (*METRIC_NAMES, "termination_reason", "layout_hash", "start_state_hash")
PATROL_REWARD_OPTIONS = ("patrol_heat_reward_weight", "patrol_team_gain_reward_weight", "patrol_drone_gain_reward_weight",
                         "patrol_revisit_reward_weight")
ENV_OPTIONS = (
    "moving_obstacles", "moving_encounters", "wind_mps", "drone_airspeed_mps", "onboard_arbitration", "observation_ages", "domain_randomization", "domain_clean_fraction", "domain_sources", "domain_severity", "domain_profile_file", "domain_map_family", "forest_extent",
    "coverage_reward_total", "collision_penalty", "completion_bonus", "battery_seconds", "battery_reserve_abort_threshold", "battery_reserve_mode", "forest_profile",
    "coverage_time_coefficient", "coverage_speed_bonus", "obstacle_risk_weight",
    "max_accepted_actions_per_drone",
    "teammate_collision_penalty",
    "mission", "sensor_shape", "scenario", "heat_decay_seconds", "heat_distance_falloff", "max_episode_timesteps",
    "cone_length_voxels", "mpc_prediction_horizon", "mpc_execution_steps", "action_mode", "nfz_training",
    "drone_count", "graph_observations", "nfz_count",
    "route_seed", "coverage_timing", "adjacent_safety", "joint_trace_limit",
    "coordinated_frontiers", "individual_discovery_fraction",
    "patrol_revisit_seconds", *PATROL_REWARD_OPTIONS,
)

PPO_PRESETS = {
    "large": dict(n_steps=2048, batch_size=2048, n_epochs=4, learning_rate=1e-4, ent_coef=0.015,
                  layers=[512, 512], normalize=True),
    "small": dict(n_steps=256, batch_size=256, n_epochs=10, learning_rate=3e-4, ent_coef=0.0001,
                  layers=[64, 64], normalize=False),
}
CATEGORICAL_MODES = {"discrete": 7, "bounded_routes": 19, "adjacent26": 27}


def voxel_count(value: str) -> int:
    count = int(value)
    if not 1 <= count <= 50:
        raise argparse.ArgumentTypeError("must be between 1 and 50")
    return count


DOMAIN_SOURCES = ("localization", "sensing", "communications", "motion", "wind", "map", "battery")


def domain_sources(value: str) -> str:
    sources = value.split(",")
    if not sources or len(set(sources)) != len(sources) or any(s not in DOMAIN_SOURCES for s in sources):
        raise argparse.ArgumentTypeError("must be a comma-separated subset of " + ",".join(DOMAIN_SOURCES))
    return ",".join(sources)


def add_geometry_options(parser):
    parser.add_argument("--moving_obstacles", action=argparse.BooleanOptionalAction, default=None,
                        help="Enable seeded moving wildlife in the local environment.")
    parser.add_argument("--moving_encounters", choices=("off", "mixed", "crossing"), default=None,
                        help="Enable independent seeded generic moving boxes.")
    parser.add_argument("--onboard_arbitration", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--observation_ages", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--forest_extent", choices=("compact", "standard", "wide"), default=None,
                        help="Fixed forest grid extent. Checkpoints require matching grid size.")
    parser.add_argument("--wind_mps", type=float, default=None, help="Peak physical wind speed in m/s.")
    parser.add_argument("--drone_airspeed_mps", type=float, default=None, help="Commanded drone airspeed in m/s.")
    parser.add_argument("--domain_randomization", action=argparse.BooleanOptionalAction, default=None,
                        help="Enable exploratory simulator domain randomization (default off).")
    parser.add_argument("--domain_map_family", choices=("auto", "forest", "corridor", "irregular"), default=None,
                        help="Select a randomized forest family.")
    parser.add_argument("--domain_profile_file", type=str, default=None,
                        help="Validated empirical fleet parameter profile JSON.")
    parser.add_argument("--domain_severity", type=float, default=None, help="Exploratory disturbance strength from 0 to 1.5.")
    parser.add_argument("--domain_sources", type=domain_sources, default=None,
                        help="Comma-separated uncertainty sources for ablation tests.")
    parser.add_argument("--domain_clean_fraction", type=float, default=None,
                        help="Probability of a nominal episode when randomization is enabled (default 0.2).")
    parser.add_argument("--forest_profile", type=int, choices=range(100), help="Fixed forest benchmark profile (0–99).")
    parser.add_argument("--battery_seconds", type=float, help="Battery lifetime in simulated seconds.")
    parser.add_argument("--battery_reserve_mode", choices=("abort", "return", "land"), default=None, help="Simulation reserve contingency.")
    parser.add_argument("--battery_reserve_abort_threshold", type=float, help="Optional estimated charge fraction at which the simulated mission aborts (0 disables).")
    parser.add_argument("--coverage_reward_total", type=float, help="Reward for discovering all traversable voxels.")
    parser.add_argument("--obstacle_risk_weight", type=float, help="Optional obstacle proximity cost per reward tick.")
    parser.add_argument("--collision_penalty", type=float, help="Penalty for NFZ, obstacle and teammate collisions.")
    parser.add_argument("--completion_bonus", type=float, help="Coverage completion reward per drone.")
    parser.add_argument("--coverage_time_coefficient", type=float, help="Quadratic coverage time cost coefficient.")
    parser.add_argument("--coverage_speed_bonus", type=float, help="Maximum bounded coverage speed bonus.")
    parser.add_argument("--max_accepted_actions_per_drone", type=int, help=argparse.SUPPRESS)
    parser.add_argument("--teammate_collision_penalty", type=float, help="Penalty magnitude for each colliding drone.")
    parser.add_argument("--nfz_count", type=int, choices=range(7),
                        help="Override scenario no-fly zone count (0–6).")
    parser.add_argument("--route_seed", type=int, help="Independent seed for following and formation routes.")
    parser.add_argument("--drone_count", type=int, choices=range(1, 7), help="Fixed roster size for this world.")
    parser.add_argument("--graph_observations", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--coordinated_frontiers", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--individual_discovery_fraction", type=float, default=None)
    parser.add_argument("--adjacent_safety", choices=("legacy", "shadow", "enforce", "estimated"), default=None)
    parser.add_argument("--action_mode", choices=("trajectory", "local_step", *CATEGORICAL_MODES),
                        help="Trajectory (default), relative XYZ, discrete moves, bounded routes, or adjacent26 one-voxel moves.")
    parser.add_argument("--nfz_training", choices=("block", "penalize"),
                        help="Local simulation: reject NFZ routes (default), or terminate with a penalty on entry.")
    parser.add_argument("--cone_length_voxels", type=voxel_count, help="Cone depth in voxels. Default 5.")
    parser.add_argument("--mpc_prediction_horizon", type=voxel_count, help="Predicted waypoints. Default 20.")
    parser.add_argument("--mpc_execution_steps", type=voxel_count, help="Committed prefix in trajectory mode (replans every voxel), otherwise batch length. Default 3.")


def add_bridge_options(parser):
    parser.add_argument("--airsim_bridge", action="store_true", help="Mirror the local scene into AirSim (off by default).")
    parser.add_argument("--airsim_url", help="AirSim bridge WebSocket URL (default ws://127.0.0.1:9080).")


def add_heat_options(parser):
    parser.add_argument("--heat_decay_seconds", type=float, help="Seconds for full heat to cool. Default 300.")
    parser.add_argument("--heat_distance_falloff", type=float, help="0 = uniform, 1 = standard, >1 = steeper.")
    parser.add_argument("--patrol_heat_reward_weight", type=float, help="Shared reward for maintaining map heat. Default 150.")
    parser.add_argument("--patrol_team_gain_reward_weight", type=float, help="Shared reward for heat added or restored. Default 200.")
    parser.add_argument("--patrol_drone_gain_reward_weight", type=float, help="Reward for the drone's credited heat gain. Default 450.")
    parser.add_argument("--patrol_revisit_reward_weight", type=float, help="Shared reward for overdue revisits. Default 300; 0 disables it.")
    parser.add_argument("--patrol_revisit_seconds", type=float, help="Minimum gap between meaningful scans for a revisit. Default 12.")


def validate_heat_options(parser, args):
    if args.heat_decay_seconds is not None and not 0.5 <= args.heat_decay_seconds <= 600:
        parser.error("--heat_decay_seconds must be between 0.5 and 600")
    if args.heat_distance_falloff is not None and not 0 <= args.heat_distance_falloff <= 4:
        parser.error("--heat_distance_falloff must be between 0 and 4")
    if args.patrol_revisit_seconds is not None and not 1 <= args.patrol_revisit_seconds <= 600:
        parser.error("--patrol_revisit_seconds must be between 1 and 600")
    for option in PATROL_REWARD_OPTIONS:
        value = getattr(args, option)
        if value is not None and (not math.isfinite(value) or value < 0):
            parser.error(f"--{option} must be finite and nonnegative")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--env_path", help="Exported Godot executable.")
    source.add_argument("--godot_path", help="Godot editor executable to run this project directly.")
    parser.add_argument("--experiment_dir", default="training/runs", type=str)
    parser.add_argument("--experiment_name", default="drone_swarm_ppo", type=str)
    parser.add_argument("--seed", default=1, type=int)
    parser.add_argument("--timesteps", "--max_timesteps", default=1_000_000, type=int)
    parser.add_argument("--max_episode_timesteps", type=int, help="Shared policy steps per episode. Use 0 to disable the cap.")
    parser.add_argument("--mission", choices=("coverage", "patrol", "following", "formation"))
    parser.add_argument("--sensor_shape", choices=("auto", "legacy", "box", "cone"))
    parser.add_argument("--scenario", choices=("standard", "open", "cluttered", "forest"))
    add_heat_options(parser)
    add_geometry_options(parser)
    add_bridge_options(parser)
    parser.add_argument("--speedup", default=4, type=int)
    parser.add_argument("--n_parallel", default=1, type=int)
    parser.add_argument("--port", default=11008, type=int)
    parser.add_argument("--action_repeat", default=1, type=int)
    parser.add_argument("--macro_actions", action="store_true", help="Use decision-based PPO with elapsed sync-tick discounting.")
    parser.add_argument("--ppo_preset", choices=PPO_PRESETS, default="large", help="PPO settings for a new model.")
    parser.add_argument("--policy_arch", choices=("shared", "flat", "graph", "no_messages"), default="shared")
    parser.add_argument("--n_steps", type=int, help="Override the preset's rollout length per agent.")
    parser.add_argument("--learning_rate", type=float, help="Learning rate for a new PPO model.")
    parser.add_argument("--entropy_coefficient", type=float, help="Entropy coefficient for a new PPO model.")
    parser.add_argument("--gamma", type=float, help="Discount per sync tick (also applies when resuming). Default 0.99 for new models.")
    parser.add_argument("--device", default="auto", help="Use CUDA when available, or select cpu or cuda explicitly.")
    parser.add_argument("--viz", action="store_true", help="Show the Godot window when using --env_path.")
    parser.add_argument("--render_count", type=int, help="Number of visible worlds when launching the Godot project.")
    parser.add_argument("--resume_model_path", default=None, type=str)
    parser.add_argument("--legacy_contract", action="store_true",
                        help="Allow an unversioned checkpoint for replay only; provenance remains unverified.")
    parser.add_argument("--resume_learning_rate", type=float, help="Override the saved optimizer's learning rate when resuming.")
    parser.add_argument("--save_model_path", type=str)
    parser.add_argument("--save_checkpoint_frequency", default=10_000, type=int,
                        help="Agent transitions between checkpoints. Use 0 to disable periodic snapshots.")
    parser.add_argument("--save_initial_model", action="store_true", help="Save the initial policy before learning.")
    parser.add_argument("--episode_log_every", type=int, default=1,
                        help="Print a summary every N completed episodes per world. 0 keeps only the saved episode data.")
    parser.add_argument("--onnx_export_path", type=str)
    parser.add_argument("--inference", action="store_true")
    parser.add_argument("--linear_lr_schedule", action=argparse.BooleanOptionalAction, default=None)
    return parser


