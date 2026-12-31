import math
import subprocess  # Shared module retained for launcher test patching.
import time
from pathlib import Path
from typing import Callable

import numpy as np
import torch
import psutil
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.logger import configure
from stable_baselines3.common.utils import set_random_seed
from stable_baselines3.common.vec_env import VecNormalize

from domain_profile import validate_profile
from checkpoints import AtomicCheckpointCallback, load_normalized_env, save_model_atomically
from diagnostics import TrainingDiagnostics
from macro_ppo import MacroPPO
from trajectory_policy import TrajectoryPolicy
from adjacent_policy import AdjacentPolicy
from graph_policy import GraphFeaturesExtractor
from run_records import append_settings, create_run
from contracts import make_contract, sha256_file, validate_contract
from training_options import (
    ACTION_METRICS, METRIC_NAMES, MONITOR_FIELDS, PATROL_REWARD_OPTIONS, ENV_OPTIONS,
    PPO_PRESETS, CATEGORICAL_MODES, DOMAIN_SOURCES, voxel_count, domain_sources,
    add_geometry_options, add_bridge_options, add_heat_options, validate_heat_options, build_parser,
)
from training_environment import (
    EpisodeMetrics, ProjectGodotEnv, ProjectParallelEnv, open_environment,
    validate_trajectory_space, validate_trajectory_checkpoint,
)
from training_export import export_onnx

class RollingBestReturnCallback(BaseCallback):
    def __init__(self, directory):
        super().__init__()
        self.directory = directory
        self.best_return = -np.inf

    def _on_step(self) -> bool:
        return True

    def _on_rollout_end(self) -> None:
        episodes = self.model.ep_info_buffer
        if not episodes:
            return
        score = float(np.mean([episode["r"] for episode in episodes]))
        if not np.isfinite(score) or score <= self.best_return:
            return
        path = self.directory / "best_model.zip"
        path = save_model_atomically(self.model, path)
        self.best_return = score
        append_settings(self.directory / "best_model_history.txt", f"Step {self.num_timesteps}", {
            "mean_training_return": score,
            "recent_agent_episodes": len(episodes),
            "model": path.resolve(),
        })
        self.logger.log(f"[Checkpoint] Best rolling training return {score:.4f} at step {self.num_timesteps:,}: {path.resolve()}")


def linear_schedule(initial_value: float, floor: float = 0.0) -> Callable[[float], float]:
    def schedule(progress_remaining: float) -> float:
        return initial_value * (floor + (1.0 - floor) * max(0.0, progress_remaining))

    return schedule


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    if args.render_count is not None:
        if not args.godot_path or not 0 <= args.render_count <= args.n_parallel:
            parser.error("--render_count requires --godot_path and must be between 0 and --n_parallel")
        args.viz = args.render_count > 0
    graph_features = args.policy_arch != "shared"
    if args.graph_observations is not None and args.graph_observations != graph_features:
        parser.error("--graph_observations must match --policy_arch")
    args.graph_observations = graph_features
    if graph_features and args.action_mode not in (None, "trajectory"):
        parser.error("Graph observations require trajectory actions")
    if (args.action_mode or "trajectory") == "trajectory":
        if args.onnx_export_path:
            parser.error("The feed-forward ONNX exporter cannot represent the autoregressive decoder. Use the zip checkpoint.")
        if not args.inference and (args.godot_path or args.env_path):
            args.macro_actions = True
    if args.device == "cpu":
        # Small per-decision batches are slower with a large CPU thread pool.
        torch.set_num_threads(1)
    if args.device.startswith("cuda") and not torch.cuda.is_available():
        parser.error("CUDA was requested but is unavailable in this Python environment. Check torch and the NVIDIA driver.")
    if args.inference and args.resume_model_path is None:
        parser.error("--inference requires --resume_model_path")
    if args.macro_actions and (args.inference or not (args.godot_path or args.env_path)):
        parser.error("Macro PPO training requires launched Godot worlds, not inference or editor mode.")
    if args.macro_actions and args.max_episode_timesteps == 0:
        parser.error("Macro PPO requires a finite episode cap.")
    if args.n_parallel < 1 or (args.n_parallel > 1 and not (args.env_path or args.godot_path)):
        parser.error("--n_parallel requires a positive count and a launched executable")
    if args.forest_profile is not None:
        parser.error("--forest_profile is reserved for held-out evaluation")
    if args.seed <= 8000099 and args.seed + args.n_parallel - 1 >= 8000000:
        parser.error("Training seeds overlap the held-out forest suite (8000000–8000099)")
    if args.airsim_bridge and (args.n_parallel != 1 or not (args.godot_path or args.env_path)):
        parser.error("The AirSim mirror requires a single simulator launched by the trainer")
    if min(args.speedup, args.action_repeat, args.timesteps) < 1 or (args.n_steps is not None and args.n_steps < 2):
        parser.error("Use positive speedup, action_repeat and timesteps, and at least two rollout steps")
    if args.max_episode_timesteps is not None and args.max_episode_timesteps < 0:
        parser.error("--max_episode_timesteps must be nonnegative")
    if args.save_checkpoint_frequency < 0:
        parser.error("--save_checkpoint_frequency must be nonnegative")
    if args.gamma is not None and not 0 < args.gamma < 1:
        parser.error("--gamma must be between 0 and 1, exclusive")
    if args.learning_rate is not None and (not math.isfinite(args.learning_rate) or args.learning_rate <= 0):
        parser.error("--learning_rate must be finite and positive")
    if args.entropy_coefficient is not None and (not math.isfinite(args.entropy_coefficient) or args.entropy_coefficient < 0):
        parser.error("--entropy_coefficient must be finite and nonnegative")
    if args.resume_model_path and (args.learning_rate is not None or args.entropy_coefficient is not None):
        parser.error("--learning_rate and --entropy_coefficient apply only to new models")
    if args.resume_learning_rate is not None and (
        not args.resume_model_path or not math.isfinite(args.resume_learning_rate) or args.resume_learning_rate <= 0
    ):
        parser.error("--resume_learning_rate requires --resume_model_path and a finite positive rate")
    if args.episode_log_every < 0:
        parser.error("--episode_log_every must be nonnegative")
    validate_heat_options(parser, args)
    for key in ("coverage_reward_total", "collision_penalty", "completion_bonus", "battery_seconds", "obstacle_risk_weight"):
        value = getattr(args, key)
        if value is not None and (not math.isfinite(value) or value < 0):
            parser.error(f"--{key} must be finite and nonnegative")
    if args.battery_reserve_mode in ("return", "land") and args.adjacent_safety not in ("enforce", "estimated"):
        parser.error("--battery_reserve_mode return or land requires enforced joint safety")
    if args.onboard_arbitration and (args.adjacent_safety != "estimated" or
            (args.domain_sources is not None and "communications" not in args.domain_sources.split(","))):
        parser.error("Onboard arbitration requires estimated safety and communications")
    if args.observation_ages and (not args.domain_randomization or args.graph_observations):
        parser.error("Observation ages require randomized shared PPO")
    if args.adjacent_safety == "estimated" and (
        not args.domain_randomization or (args.domain_sources is not None and "localization" not in args.domain_sources.split(","))
    ):
        parser.error("--adjacent_safety estimated requires --domain_randomization and the localization source")
    if args.battery_reserve_abort_threshold is not None and not 0 <= args.battery_reserve_abort_threshold < 1:
        parser.error("--battery_reserve_abort_threshold must be in [0, 1)")
    if args.domain_profile_file is not None:
        if not args.domain_randomization or args.domain_severity not in (None, 1.0):
            parser.error("Empirical profiles require domain randomization and severity 1")
        try:
            validate_profile(args.domain_profile_file)
        except (OSError, ValueError, TypeError) as error:
            parser.error(str(error))
    if args.wind_mps is not None and (not math.isfinite(args.wind_mps) or not 0 <= args.wind_mps <= 30 or not args.domain_randomization or (args.domain_sources is not None and "wind" not in args.domain_sources.split(","))):
        parser.error("--wind_mps requires wind randomization and a value from 0 to 30")
    if args.drone_airspeed_mps is not None and (not math.isfinite(args.drone_airspeed_mps) or args.drone_airspeed_mps < 0):
        parser.error("--drone_airspeed_mps must be finite and nonnegative")
    if args.domain_severity is not None and not 0 <= args.domain_severity <= 1.5:
        parser.error("--domain_severity must be between 0 and 1.5")
    if args.domain_clean_fraction is not None and not 0 <= args.domain_clean_fraction <= 1:
        parser.error("--domain_clean_fraction must be between 0 and 1")
    if args.individual_discovery_fraction is not None and not 0 <= args.individual_discovery_fraction <= 1:
        parser.error("--individual_discovery_fraction must be between 0 and 1")
    if args.battery_seconds == 0:
        parser.error("--battery_seconds must be positive")
    if args.teammate_collision_penalty is not None and (
        not math.isfinite(args.teammate_collision_penalty) or args.teammate_collision_penalty < 0
    ):
        parser.error("--teammate_collision_penalty must be finite and nonnegative")
    if not (args.godot_path or args.env_path) and any(
        getattr(args, key) is not None
        for key in ENV_OPTIONS
    ):
        parser.error("Set mission options in Godot's Inspector for editor mode, or provide an executable")

    set_random_seed(args.seed)
    directory, record = create_run(args.experiment_dir, args.experiment_name, args)
    try:
        with open_environment(args, monitor_path=str(directory / "episodes"), godot_log_path=directory / "godot.log") as env:
            worlds = [world or {} for world in env.venv.get_run_settings()]
            append_settings(record, "Godot", {
                "worlds": worlds,
                "agent_count": env.num_envs,
                "observation_shape": env.observation_space["obs"].shape,
                "action_shape": env.action_space.shape,
                "action_space": str(env.action_space),
            })
            run(args, env, directory, record, worlds)
    except BaseException as error:
        append_settings(record, "Outcome", {"status": type(error).__name__, "detail": str(error)})
        raise


def run(args, env, directory, record, worlds):
    contract = make_contract(worlds, env.observation_space["obs"].shape, env.action_space)
    import json
    executable = args.godot_path or args.env_path
    contract["engine_binary_sha256"] = sha256_file(executable) if executable else None
    contract["launch_parameters"] = vars(args)
    parent = Path(args.resume_model_path) if args.resume_model_path else None
    if parent and not parent.is_file() and parent.suffix != ".zip":
        parent = parent.with_suffix(".zip")
    contract["parent_checkpoint_sha256"] = sha256_file(parent) if parent else None
    (directory / "contract.json").write_text(json.dumps(contract, indent=2) + "\n", encoding="utf-8")
    trajectory = worlds[0].get("action_mode") == "trajectory"
    if trajectory and args.onnx_export_path:
        raise ValueError("Autoregressive trajectory checkpoints require Python inference.")
    model_type = MacroPPO if args.macro_actions else PPO
    if args.macro_actions and (not all(
        world.get("macro_actions") and world.get("shared_episode") and world.get("max_episode_timesteps", 0) > 0
        for world in worlds
    )):
        raise RuntimeError("Macro PPO needs an updated Godot build with readiness, shared episodes, and a finite cap.")
    if args.resume_model_path:
        env = load_normalized_env(args.resume_model_path, env, training=not args.inference)
        print(f"Loading model: {Path(args.resume_model_path).resolve()}")
        overrides = {"gamma": args.gamma} if args.gamma is not None else {}
        if args.gamma is not None and isinstance(env, VecNormalize):
            env.gamma = args.gamma
        if args.resume_learning_rate is not None:
            overrides["learning_rate"] = args.resume_learning_rate
        model = model_type.load(
            args.resume_model_path, env=env, tensorboard_log=str(directory / "tensorboard"), device=args.device,
            **overrides,
        )
        if getattr(model, "simulator_contract", None) is not None or not args.legacy_contract:
            validate_contract(getattr(model, "simulator_contract", None), contract)
        elif args.inference:
            append_settings(record, "Legacy checkpoint", {"contract_verified": False})
        else:
            raise ValueError("Unversioned checkpoints cannot be resumed with a verified contract.")
        if trajectory:
            validate_trajectory_checkpoint(model, env)
        if not args.inference and getattr(model, "policy_arch", "shared") != args.policy_arch:
            raise ValueError("Resume with the checkpoint's policy architecture.")
        if not args.inference and getattr(model, "uses_macro_actions", False) != args.macro_actions:
            raise ValueError("Resume with the same tick-based or macro trainer used by the checkpoint.")
        if not args.inference:
            # The new run's rolling scores must not include episodes from an older objective.
            model.ep_info_buffer = None
            model.ep_success_buffer = None
    else:
        preset = PPO_PRESETS[args.ppo_preset]
        gamma = 0.99 if args.gamma is None else args.gamma
        n_steps = args.n_steps if args.n_steps is not None else preset["n_steps"]
        rollout_size = n_steps * env.num_envs
        batch_size = min(n_steps, preset["batch_size"])
        while rollout_size % batch_size and batch_size > 2:
            batch_size -= 1
        rate = preset["learning_rate"] if args.learning_rate is None else args.learning_rate
        schedule = args.linear_lr_schedule if args.linear_lr_schedule is not None else preset["normalize"]
        learning_rate = linear_schedule(rate, floor=0.1 if preset["normalize"] else 0.0) if schedule else rate
        if preset["normalize"] and not trajectory:
            env = VecNormalize(env, norm_obs=worlds[0].get("action_mode") != "adjacent26", norm_reward=not args.macro_actions, clip_obs=10.0, clip_reward=10.0, gamma=gamma)
        policy_kwargs = {"net_arch": {"pi": preset["layers"], "vf": preset["layers"]}}
        if args.policy_arch in ("graph", "no_messages"):
            world = worlds[0]
            policy_kwargs.update(features_extractor_class=GraphFeaturesExtractor, features_extractor_kwargs={
                "capacity": world["peer_capacity"], "horizon": world["trajectory_waypoints"],
                "state_offset": world["peer_state_offset"], "plan_offset": world["peer_plan_offset"],
                "messages": args.policy_arch == "graph",
            })
        model = model_type(
            TrajectoryPolicy if trajectory else (AdjacentPolicy if worlds[0].get("action_mode") == "adjacent26" else "MultiInputPolicy"),
            env,
            ent_coef=preset["ent_coef"] if args.entropy_coefficient is None else args.entropy_coefficient,
            learning_rate=learning_rate,
            n_steps=n_steps,
            batch_size=batch_size,
            n_epochs=preset["n_epochs"],
            gamma=gamma,
            gae_lambda=0.95,
            policy_kwargs=policy_kwargs,
            verbose=2,
            tensorboard_log=str(directory / "tensorboard"),
            device=args.device,
        )

    if not args.inference:
        model.uses_macro_actions = args.macro_actions
        model.policy_arch = args.policy_arch
    model.simulator_contract = contract
    model._run_checkpoint_index = str((directory / "checkpoint_index.json").resolve())

    append_settings(record, "PPO", {
        key: getattr(model, key)
        for key in ("n_steps", "batch_size", "n_epochs", "gamma", "gae_lambda", "ent_coef", "vf_coef", "max_grad_norm", "device")
    } | {
        "learning_rate": model.lr_schedule(1.0),
        "learning_rate_final": model.lr_schedule(0.0),
        "clip_range": model.clip_range(1.0),
        "starting_model_timesteps": model.num_timesteps,
        "timestep_unit": "completed drone decisions" if args.macro_actions else "drone transitions per sync tick",
        "network": model.policy.net_arch,
        "policy_class": type(model.policy).__name__,
        "policy_arch": args.policy_arch,
        "parameter_count": sum(p.numel() for p in model.policy.parameters()),
        "normalize_observations": isinstance(env, VecNormalize) and env.norm_obs,
        "normalize_rewards": isinstance(env, VecNormalize) and env.norm_reward,
    })

    summary = "; ".join(
        f"{world.get('scenario', 'unknown map')}, {world.get('mission', 'unknown mission')}, "
        f"controller={world.get('action_mode', 'unknown')}, nfz_training={world.get('nfz_training', 'block')}"
        for world in worlds
    )
    launch = f"[Environment] {summary} | actions {env.action_space} | {env.num_envs} agents"

    if args.inference:
        print(launch)
        obs = env.reset()
        for _ in range(args.timesteps):
            action, _state = model.predict(obs, deterministic=True)
            obs, _reward, _done, _info = env.step(action)
        append_settings(record, "Outcome", {"status": "complete", "steps": args.timesteps})
        return

    rollout_keys = ["coverage_pct", "drone_distance", *ACTION_METRICS]
    if worlds[0].get("mission") == "following":
        rollout_keys = ["contact_fraction", "distance_error", "longest_loss", "reacquisition_seconds", *ACTION_METRICS]
    elif worlds[0].get("mission") == "formation":
        rollout_keys = ["formation_rms", "formation_worst", "formation_time", "minimum_separation", *ACTION_METRICS]
    if "drone_distance" not in rollout_keys:
        rollout_keys.append("drone_distance")
    if any(world.get("mission") == "patrol" for world in worlds):
        rollout_keys.extend(("patrol_heat_score", "patrol_heat_pct", "patrol_mean_heat_pct", "patrol_mean_cold_pct",
                             "patrol_team_heat_gain", "patrol_drone_heat_gain", "patrol_revisit_events", "patrol_revisited_pct"))
    callbacks = [RollingBestReturnCallback(directory), TrainingDiagnostics(
        directory / "swarm_episodes.csv", worlds, args.episode_log_every, rollout_keys,
    )]
    if args.save_checkpoint_frequency:
        checkpoint_dir = directory / "checkpoints"
        checkpoint_dir.mkdir(parents=True, exist_ok=True)
        callbacks.append(
            AtomicCheckpointCallback(
                save_freq=max(args.save_checkpoint_frequency // max(env.num_envs, 1), 1),
                save_path=str(checkpoint_dir),
                name_prefix=args.experiment_name,
                every_decisions=args.save_checkpoint_frequency if args.macro_actions else None,
            )
        )

    logger = configure(str(directory), ["stdout", "log", "csv", "tensorboard"])
    model.set_logger(logger)
    logger.log(launch)
    if args.save_initial_model and args.resume_model_path is None:
        initial_path = save_model_atomically(model, directory / "initial_model.zip")
        logger.log(f"Saved initial policy: {initial_path.resolve()}")
    started = time.perf_counter()
    try:
        model.learn(
            total_timesteps=args.timesteps,
            callback=callbacks,
            reset_num_timesteps=args.resume_model_path is None,
        )
    except KeyboardInterrupt:
        path = directory / "interrupted_model.zip"
        path = save_model_atomically(model, path)
        print(f"Saved interrupted run at step {model.num_timesteps:,}: {path.resolve()}")
        append_settings(record, "Outcome", {
            "status": "interrupted", "model": path.resolve(), "model_timesteps": model.num_timesteps,
        })
        return
    finally:
        logger.close()
    save_path = Path(args.save_model_path or directory / "final_model.zip").with_suffix(".zip")
    print(f"Saving model: {save_path.resolve()}")
    save_path = save_model_atomically(model, save_path)

    if args.onnx_export_path:
        onnx_path = Path(args.onnx_export_path).with_suffix(".onnx")
        onnx_path.parent.mkdir(parents=True, exist_ok=True)
        print(f"Exporting ONNX: {onnx_path.resolve()}")
        export_onnx(model, onnx_path)
    append_settings(record, "Outcome", {
        "status": "complete", "model": save_path.resolve(), "model_timesteps": model.num_timesteps,
        "training_wall_seconds": time.perf_counter() - started,
        "process_rss_bytes": psutil.Process().memory_info().rss,
    })


if __name__ == "__main__":
    main()
