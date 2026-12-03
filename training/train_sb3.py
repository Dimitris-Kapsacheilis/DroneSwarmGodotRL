import argparse
import subprocess
from contextlib import contextmanager
from pathlib import Path
from typing import Callable

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.utils import set_random_seed
from stable_baselines3.common.vec_env import VecEnvWrapper, VecMonitor

from godot_rl.wrappers.stable_baselines_wrapper import StableBaselinesGodotEnv


METRIC_NAMES = (
    "coverage_pct",
    "is_success",
    "hit_obstacle",
    "hit_nfz",
    "hit_teammate",
    "battery_depleted",
)


class EpisodeMetrics(VecEnvWrapper):
    def reset(self):
        return self._policy_observation(self.venv.reset())

    def step_wait(self):
        obs, rewards, dones, infos = self.venv.step_wait()
        infos = [dict(info) for info in infos]
        for index, info in enumerate(infos):
            if not dones[index]:
                continue
            legacy_metrics = obs.get("_metrics")
            for metric_index, name in enumerate(METRIC_NAMES):
                fallback = legacy_metrics[index][metric_index] if legacy_metrics is not None else 0
                info.setdefault(name, fallback)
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


@contextmanager
def open_environment(args, godot_args=()):
    process = None
    env = None
    try:
        if args.godot_path:
            project = Path(__file__).resolve().parents[1]
            command = [str(Path(args.godot_path).resolve()), "--path", str(project)]
            if not args.viz:
                command.extend(("--headless", "--disable-render-loop"))
            command.extend(godot_args)
            command.extend((
                "--",
                f"--port={args.port}",
                f"--env_seed={args.seed}",
                f"--speedup={args.speedup}",
                f"--action_repeat={args.action_repeat}",
            ))
            process = subprocess.Popen(command)

        env = StableBaselinesGodotEnv(
            env_path=args.env_path,
            show_window=args.viz,
            seed=args.seed,
            n_parallel=args.n_parallel,
            speedup=args.speedup,
            action_repeat=args.action_repeat,
            port=args.port,
        )
        yield VecMonitor(EpisodeMetrics(env), info_keywords=METRIC_NAMES)
    finally:
        try:
            if env is not None:
                env.close()
        finally:
            if process is not None:
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=3)


def linear_schedule(initial_value: float) -> Callable[[float], float]:
    def schedule(progress_remaining: float) -> float:
        return progress_remaining * initial_value

    return schedule


def export_onnx(model: PPO, path: Path) -> None:
    from inspect import signature

    import torch
    from godot_rl.wrappers.onnx.stable_baselines_export import OnnxablePolicy, verify_onnx_export

    policy = model.policy.to("cpu")
    exporter = OnnxablePolicy(
        obs_keys=["obs"],
        features_extractor=policy.features_extractor,
        mlp_extractor=policy.mlp_extractor,
        action_net=policy.action_net,
        value_net=policy.value_net,
    )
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
    verify_onnx_export(model, str(path))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--env_path", help="Exported Godot executable.")
    source.add_argument("--godot_path", help="Godot editor executable to run this project directly.")
    parser.add_argument("--experiment_dir", default="training/logs/sb3", type=str)
    parser.add_argument("--experiment_name", default="drone_swarm_ppo", type=str)
    parser.add_argument("--seed", default=1, type=int)
    parser.add_argument("--timesteps", default=1_000_000, type=int)
    parser.add_argument("--speedup", default=4, type=int)
    parser.add_argument("--n_parallel", default=1, type=int)
    parser.add_argument("--port", default=11008, type=int)
    parser.add_argument("--action_repeat", default=1, type=int)
    parser.add_argument("--n_steps", default=256, type=int, help="Rollout length per agent.")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--viz", action="store_true", help="Show the Godot window when using --env_path.")
    parser.add_argument("--resume_model_path", default=None, type=str)
    parser.add_argument("--save_model_path", default="training/models/drone_swarm_ppo.zip", type=str)
    parser.add_argument("--save_checkpoint_frequency", default=100_000, type=int)
    parser.add_argument("--onnx_export_path", type=str)
    parser.add_argument("--inference", action="store_true")
    parser.add_argument("--linear_lr_schedule", action="store_true")
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    if args.inference and args.resume_model_path is None:
        parser.error("--inference requires --resume_model_path")
    if args.n_parallel < 1 or (args.n_parallel > 1 and not args.env_path):
        parser.error("--n_parallel must be positive and requires --env_path for multiple instances")
    if min(args.speedup, args.action_repeat, args.timesteps) < 1 or args.n_steps < 2:
        parser.error("Use positive speedup, action_repeat and timesteps, and at least two rollout steps")

    set_random_seed(args.seed)
    with open_environment(args) as env:
        run(args, env)


def run(args, env):
    learning_rate = linear_schedule(0.0003) if args.linear_lr_schedule else 0.0003

    if args.resume_model_path:
        print(f"Loading model: {Path(args.resume_model_path).resolve()}")
        model = PPO.load(
            args.resume_model_path, env=env, tensorboard_log=args.experiment_dir, device=args.device
        )
    else:
        model = PPO(
            "MultiInputPolicy",
            env,
            ent_coef=0.0001,
            learning_rate=learning_rate,
            n_steps=args.n_steps,
            batch_size=min(args.n_steps, 256),
            gamma=0.99,
            gae_lambda=0.95,
            verbose=2,
            tensorboard_log=args.experiment_dir,
            device=args.device,
        )

    if args.inference:
        obs = env.reset()
        for _ in range(args.timesteps):
            action, _state = model.predict(obs, deterministic=True)
            obs, _reward, _done, _info = env.step(action)
        return

    callbacks = []
    if args.save_checkpoint_frequency:
        checkpoint_dir = Path(args.experiment_dir) / f"{args.experiment_name}_checkpoints"
        checkpoint_dir.mkdir(parents=True, exist_ok=True)
        callbacks.append(
            CheckpointCallback(
                save_freq=max(args.save_checkpoint_frequency // max(env.num_envs, 1), 1),
                save_path=str(checkpoint_dir),
                name_prefix=args.experiment_name,
            )
        )

    model.learn(
        total_timesteps=args.timesteps,
        tb_log_name=args.experiment_name,
        callback=callbacks or None,
        reset_num_timesteps=args.resume_model_path is None,
    )
    if args.save_model_path:
        save_path = Path(args.save_model_path).with_suffix(".zip")
        save_path.parent.mkdir(parents=True, exist_ok=True)
        print(f"Saving model: {save_path.resolve()}")
        model.save(save_path)

    if args.onnx_export_path:
        onnx_path = Path(args.onnx_export_path).with_suffix(".onnx")
        onnx_path.parent.mkdir(parents=True, exist_ok=True)
        print(f"Exporting ONNX: {onnx_path.resolve()}")
        export_onnx(model, onnx_path)


if __name__ == "__main__":
    main()
