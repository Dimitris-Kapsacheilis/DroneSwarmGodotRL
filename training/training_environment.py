import math
import subprocess
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from gymnasium import spaces
from stable_baselines3.common.vec_env import VecEnvWrapper, VecMonitor, VecNormalize
from godot_rl.wrappers.stable_baselines_wrapper import StableBaselinesGodotEnv
from godot_rl.core.godot_env import GodotEnv
from domain_profile import validate_profile
from trajectory_policy import TrajectoryPolicy
from training_options import (
    CATEGORICAL_MODES, ENV_OPTIONS, METRIC_NAMES, MONITOR_FIELDS, PATROL_REWARD_OPTIONS,
)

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
    if "domain_profile_file" in options:
        options["domain_profile_file"] = str(Path(options["domain_profile_file"]).resolve())
    if "moving_obstacles" in options:
        options["moving_obstacles"] = str(options["moving_obstacles"]).lower()
    if "domain_randomization" in options:
        options["domain_randomization"] = str(options["domain_randomization"]).lower()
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
        if args.moving_encounters is not None and any(
            world.get("moving_encounters", "off") != args.moving_encounters for world in settings
        ):
            raise RuntimeError("The simulator did not apply the requested moving-encounter setting.")
        if args.moving_obstacles is not None and any(
            world.get("moving_obstacles", False) != args.moving_obstacles for world in settings
        ):
            raise RuntimeError("The simulator did not apply the requested moving-obstacle setting.")
        if args.domain_randomization is not None and any(
            world.get("domain_randomization") != args.domain_randomization
            or world.get("domain_randomization_version") != ("exploratory_v8" if args.domain_randomization else "exploratory_v1") for world in settings
        ):
            raise RuntimeError("The simulator did not apply the requested domain randomization version.")
        if args.domain_sources is not None and any(
            world.get("domain_sources") != args.domain_sources for world in settings
        ):
            raise RuntimeError("The simulator did not apply the requested domain sources.")
        if args.battery_reserve_abort_threshold is not None and any(
            not math.isclose(world.get("battery_reserve_abort_threshold", -1.0), args.battery_reserve_abort_threshold, abs_tol=1e-6)
            for world in settings
        ):
            raise RuntimeError("The simulator did not apply the requested battery reserve threshold.")
        for key in ("onboard_arbitration", "observation_ages"):
            requested = getattr(args, key, None)
            if requested is not None and any(w.get(key, False) != requested for w in settings):
                raise RuntimeError(f"Simulator did not apply {key}")
        expected_profile_hash = validate_profile(args.domain_profile_file) if args.domain_profile_file else ""
        if any(world.get("domain_profile_sha256", "") != expected_profile_hash for world in settings):
            raise RuntimeError("The simulator applied a different empirical profile.")
        if args.domain_severity is not None and any(
            not math.isclose(world.get("domain_severity", -1.0), args.domain_severity, abs_tol=1e-6)
            for world in settings
        ):
            raise RuntimeError("The simulator did not apply the requested domain severity.")
        if args.domain_clean_fraction is not None and any(
            not math.isclose(world.get("domain_clean_fraction", -1.0), args.domain_clean_fraction, abs_tol=1e-6)
            for world in settings
        ):
            raise RuntimeError("The simulator did not apply the requested clean episode fraction.")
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


