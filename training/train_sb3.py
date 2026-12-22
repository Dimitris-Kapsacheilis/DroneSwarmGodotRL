import argparse
import math
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path
from typing import Callable

import numpy as np
import torch
import psutil
from gymnasium import spaces
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.logger import configure
from stable_baselines3.common.utils import set_random_seed
from stable_baselines3.common.vec_env import VecEnvWrapper, VecMonitor, VecNormalize

from godot_rl.wrappers.stable_baselines_wrapper import StableBaselinesGodotEnv
from godot_rl.core.godot_env import GodotEnv
from checkpoints import AtomicCheckpointCallback, load_normalized_env, save_model_atomically
from diagnostics import TrainingDiagnostics
from macro_ppo import MacroPPO
from trajectory_policy import TrajectoryPolicy
from adjacent_policy import AdjacentPolicy
from graph_policy import GraphFeaturesExtractor
from run_records import append_settings, create_run
from contracts import make_contract, sha256_file, validate_contract


ACTION_METRICS = (
    "busy_action_pct", "rejected_moves", "safety_aborts", "hold_action_pct",
    "started_move_pct", "static_rejections", "dynamic_rejections",
)
METRIC_NAMES = (
    "coverage_pct",
    "is_success",
    "hit_obstacle",
    "hit_nfz",
    "hit_teammate",
    "battery_depleted",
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
    "coverage_reward_total", "collision_penalty", "completion_bonus", "battery_seconds", "forest_profile",
    "coverage_time_coefficient", "coverage_speed_bonus",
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


def voxel_count(value: str) -> int:
    count = int(value)
    if not 1 <= count <= 50:
        raise argparse.ArgumentTypeError("must be between 1 and 50")
    return count


def add_geometry_options(parser):
    parser.add_argument("--forest_profile", type=int, choices=range(100), help="Fixed forest benchmark profile (0–99).")
    parser.add_argument("--battery_seconds", type=float, help="Battery lifetime in simulated seconds.")
    parser.add_argument("--coverage_reward_total", type=float, help="Reward for discovering all traversable voxels.")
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
    parser.add_argument("--adjacent_safety", choices=("legacy", "shadow", "enforce"), default=None)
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


class EpisodeMetrics(VecEnvWrapper):
    def get_run_settings(self):
        return [world.call("get_run_settings")[0] for world in self.venv.envs]

    def reset(self):
        return self._policy_observation(self.venv.reset())

    def step_wait(self):
        obs, rewards, dones, infos = self.venv.step_wait()
        infos = [dict(info) for info in infos]
        for index, info in enumerate(infos):
            if not dones[index]:
                continue
            if not info.get("layout_hash") or not info.get("start_state_hash"):
                raise RuntimeError("The simulator ended an episode without a valid reset state.")
            legacy_metrics = obs.get("_metrics")
            if legacy_metrics is None and "terminal_observation" in info:
                terminal_metrics = info["terminal_observation"].get("_metrics", ())
            else:
                terminal_metrics = legacy_metrics[index] if legacy_metrics is not None else ()
            for metric_index, name in enumerate(METRIC_NAMES):
                fallback = terminal_metrics[metric_index] if metric_index < len(terminal_metrics) else 0
                info.setdefault(name, fallback)
            if not info.get("termination_reason"):
                info["termination_reason"] = "Time limit" if info.get("TimeLimit.truncated") else "Unspecified"
            if "terminal_observation" in info:
                info["terminal_observation"] = {
                    key: np.asarray(value, dtype=self.observation_space[key].dtype)
                    for key, value in info["terminal_observation"].items()
                    if key in self.observation_space.spaces
                }
        return self._policy_observation(obs), rewards, dones, infos

    def _policy_observation(self, obs):
        return {
            key: np.asarray(obs[key], dtype=space.dtype)
            for key, space in self.observation_space.spaces.items()
        }


def validate_trajectory_space(space, worlds, options):
    if not isinstance(space, spaces.MultiDiscrete) or space.nvec.ndim != 1 or not np.all(space.nvec == 6):
        raise RuntimeError("Trajectory mode requires one six-direction action per waypoint. Re-export the current project.")
    horizon = len(space.nvec)
    if horizon != options.get("mpc_prediction_horizon", horizon):
        raise RuntimeError("The Godot build did not apply the requested trajectory horizon.")
    for world in worlds:
        if (not world or world.get("action_mode") != "trajectory"
                or world.get("trajectory_encoding") != "adjacent_gru_v1"
                or world.get("trajectory_waypoints") != horizon):
            raise RuntimeError("Trajectory mode requires the current Godot project or a fresh export.")
        committed = world.get("trajectory_execution_waypoints", 0)
        if not 1 <= committed <= horizon or committed != min(horizon, options.get("mpc_execution_steps", committed)):
            raise RuntimeError("Godot reported an incompatible number of committed trajectory steps.")


def validate_trajectory_checkpoint(model, env):
    if not isinstance(model.policy, TrajectoryPolicy):
        raise ValueError("This checkpoint does not use the autoregressive trajectory policy.")
    if isinstance(env, VecNormalize) and env.norm_obs:
        raise ValueError("Trajectory decoding needs raw boundary distances and commitment flags. Check the normalization file.")


class ProjectGodotEnv(GodotEnv):
    def _launch_env(self, path, port, show_window, framerate, seed, action_repeat, speedup, **options):
        project = Path(__file__).resolve().parents[1]
        command = [str(path), '--path', str(project)]
        if not show_window:
            command.extend(['--headless', '--disable-render-loop'])
        command.extend(['--', f'--port={port}', f'--env_seed={seed}',
                        f'--speedup={speedup}', f'--action_repeat={action_repeat}'])
        command.extend(f'--{key}={str(value).lower() if isinstance(value, bool) else value}'
                       for key, value in options.items())
        self.proc = subprocess.Popen(command, creationflags=getattr(subprocess, 'CREATE_NEW_PROCESS_GROUP', 0))


class ProjectParallelEnv(StableBaselinesGodotEnv):
    def __init__(self, path, count, args, options):
        self.envs = []
        self.n_parallel = count
        self.results = None
        try:
            for index in range(count):
                self.envs.append(ProjectGodotEnv(env_path=str(path), convert_action_space=True,
                    port=args.port + index, seed=args.seed + index,
                    show_window=index < (args.render_count if args.render_count is not None else (count if args.viz else 0)),
                    speedup=args.speedup, action_repeat=args.action_repeat, **options))
        except Exception:
            self.close()
            raise
        self._check_valid_action_space()


@contextmanager
def open_environment(args, godot_args=(), monitor_path=None, godot_log_path=None):
    process = None
    env = None
    monitored = None
    options = {
        key: getattr(args, key)
        for key in ENV_OPTIONS
        if getattr(args, key, None) is not None
    }
    if getattr(args, "macro_actions", False):
        options["macro_actions"] = "true"
    options["airsim_bridge"] = "true" if args.airsim_bridge else "false"
    if args.airsim_url:
        options["airsim_url"] = args.airsim_url
    try:
        if args.godot_path and args.n_parallel == 1:
            project = Path(__file__).resolve().parents[1]
            command = [str(Path(args.godot_path).resolve()), "--path", str(project)]
            if not args.viz:
                command.extend(("--headless", "--disable-render-loop"))
            if godot_log_path is not None:
                command.extend(("--log-file", str(godot_log_path.resolve())))
            command.extend(godot_args)
            command.extend((
                "--",
                f"--port={args.port}",
                f"--env_seed={args.seed}",
                f"--speedup={args.speedup}",
                f"--action_repeat={args.action_repeat}",
                *(f"--{key}={str(value).lower() if isinstance(value, bool) else value}" for key, value in options.items()),
            ))
            process = subprocess.Popen(command, creationflags=getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0))

        if args.godot_path and args.n_parallel > 1:
            env = ProjectParallelEnv(Path(args.godot_path).resolve(), args.n_parallel, args, options)
        else:
            env = StableBaselinesGodotEnv(
            env_path=args.env_path,
            show_window=args.viz,
            seed=args.seed,
            n_parallel=args.n_parallel,
            speedup=args.speedup,
            action_repeat=args.action_repeat,
            port=args.port,
            **options,
            )
        metrics = EpisodeMetrics(env)
        monitored = VecMonitor(metrics, filename=monitor_path, info_keywords=MONITOR_FIELDS)
        mode = options.get("action_mode")
        requested_weights = {key: options[key] for key in (*PATROL_REWARD_OPTIONS, "patrol_revisit_seconds") if key in options}
        wants_penalties = options.get("nfz_training") == "penalize"
        settings = metrics.get_run_settings()
        if any(not world or not world.get("spawn_valid") or world.get("initial_free_voxels", 0) <= 0
               for world in settings):
            raise RuntimeError("The simulator has an invalid spawn or empty traversable grid.")
        if args.drone_count is not None and any(w["agent_count"] != args.drone_count for w in settings):
            raise RuntimeError("The simulator did not apply the requested roster size.")
        if args.graph_observations is not None and any(w["graph_observations"] != args.graph_observations for w in settings):
            raise RuntimeError("The simulator did not apply the requested observation schema.")
        if wants_penalties and any(not world or world.get("nfz_training") != "penalize" for world in settings):
            raise RuntimeError("The Godot build did not apply simulated NFZ penalties. Re-export the current project.")
        if requested_weights and any(not world or any(
            world.get(key) is None or not math.isclose(world[key], value, rel_tol=1e-6)
            for key, value in requested_weights.items()
        ) for world in settings):
            raise RuntimeError("The Godot build did not apply the requested patrol settings. Re-export the current project.")
        if mode == "trajectory" or (mode is None and any(world and world.get("action_mode") == "trajectory" for world in settings)):
            validate_trajectory_space(monitored.action_space, settings, options)
        elif mode == "local_step" or mode in CATEGORICAL_MODES:
            space = monitored.action_space
            if mode == "local_step":
                correct_space = isinstance(space, spaces.Box) and space.shape == (3,)
            else:
                count = CATEGORICAL_MODES[mode]
                correct_space = (
                    isinstance(space, spaces.MultiDiscrete) and np.array_equal(space.nvec, [count])
                    or isinstance(space, spaces.Discrete) and space.n == count
                )
            if not correct_space or any(not world or world.get("action_mode") != mode for world in settings):
                raise RuntimeError(f"The Godot build did not apply {mode} mode. Re-export the current project.")
        yield monitored
    finally:
        try:
            if monitored is not None:
                monitored.close()
            elif env is not None:
                env.close()
        finally:
            if process is not None:
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=3)


def linear_schedule(initial_value: float, floor: float = 0.0) -> Callable[[float], float]:
    def schedule(progress_remaining: float) -> float:
        return initial_value * (floor + (1.0 - floor) * max(0.0, progress_remaining))

    return schedule


def export_onnx(model: PPO, path: Path) -> None:
    from inspect import signature

    import onnxruntime
    from godot_rl.wrappers.onnx.stable_baselines_export import OnnxablePolicy

    policy = model.policy.to("cpu")
    exporter = OnnxablePolicy(
        obs_keys=["obs"],
        features_extractor=policy.features_extractor,
        mlp_extractor=policy.mlp_extractor,
        action_net=policy.action_net,
        value_net=policy.value_net,
    )
    normalizer = model.get_vec_normalize_env()
    if normalizer is not None and normalizer.norm_obs:
        class NormalizeAndPredict(torch.nn.Module):
            def __init__(self, base):
                super().__init__()
                self.base = base
                stats = normalizer.obs_rms["obs"]
                self.register_buffer("mean", torch.as_tensor(stats.mean, dtype=torch.float32))
                self.register_buffer("scale", torch.as_tensor(np.sqrt(stats.var + normalizer.epsilon), dtype=torch.float32))
                self.clip = normalizer.clip_obs

            def forward(self, obs, state_ins):
                normalized = ((obs[0] - self.mean) / self.scale).clamp(-self.clip, self.clip)
                return self.base([normalized], state_ins)

        exporter = NormalizeAndPredict(exporter)
    sample = torch.zeros(1, *model.observation_space["obs"].shape)
    # Godot RL Agents' ONNX runtime expects the opset-17 tensor interface.
    options = {"dynamo": False} if "dynamo" in signature(torch.onnx.export).parameters else {}
    torch.onnx.export(
        exporter,
        ([sample], torch.zeros(1)),
        str(path),
        opset_version=17,
        input_names=["obs", "state_ins"],
        output_names=["output", "state_outs"],
        dynamic_axes={name: {0: "batch_size"} for name in ("obs", "state_ins", "output", "state_outs")},
        **options,
    )
    inputs = np.random.default_rng(42).uniform(-1, 1, (4, *sample.shape[1:])).astype(np.float32)
    policy_obs = {"obs": inputs}
    if normalizer is not None and normalizer.norm_obs:
        policy_obs = normalizer.normalize_obs(policy_obs)
    expected, _ = model.predict(policy_obs, deterministic=True)
    session = onnxruntime.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    actions, _ = session.run(None, {"obs": inputs, "state_ins": np.zeros(4, dtype=np.float32)})
    if isinstance(model.action_space, spaces.Box):
        np.testing.assert_allclose(actions.clip(model.action_space.low, model.action_space.high), expected, atol=1e-5)
    else:
        np.testing.assert_array_equal(actions.argmax(axis=1).reshape(expected.shape), expected)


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
    parser.add_argument("--episode_log_every", type=int, default=1,
                        help="Print a summary every N completed episodes per world. 0 keeps only the saved episode data.")
    parser.add_argument("--onnx_export_path", type=str)
    parser.add_argument("--inference", action="store_true")
    parser.add_argument("--linear_lr_schedule", action=argparse.BooleanOptionalAction, default=None)
    return parser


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
    if args.resume_learning_rate is not None and (
        not args.resume_model_path or not math.isfinite(args.resume_learning_rate) or args.resume_learning_rate <= 0
    ):
        parser.error("--resume_learning_rate requires --resume_model_path and a finite positive rate")
    if args.episode_log_every < 0:
        parser.error("--episode_log_every must be nonnegative")
    validate_heat_options(parser, args)
    for key in ("coverage_reward_total", "collision_penalty", "completion_bonus", "battery_seconds"):
        value = getattr(args, key)
        if value is not None and (not math.isfinite(value) or value < 0):
            parser.error(f"--{key} must be finite and nonnegative")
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
        rate = preset["learning_rate"]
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
            ent_coef=preset["ent_coef"],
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
