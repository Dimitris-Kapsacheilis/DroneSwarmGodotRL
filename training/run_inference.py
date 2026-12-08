import argparse
import pathlib
import time
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env.vec_monitor import VecMonitor

from godot_rl.wrappers.stable_baselines_wrapper import StableBaselinesGodotEnv
from checkpoints import load_normalized_env
from train_sb3 import EpisodeMetrics


def parse_args():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--env_path", default=None, type=str, help="Path to Godot binary (omit for in-editor)")
    parser.add_argument("--model_path", required=True, type=str, help="Path to .zip model file")
    parser.add_argument("--seed", default=42, type=int)
    parser.add_argument("--fps", default=60, type=int, help="Target display FPS")
    parser.add_argument("--speedup", default=1, type=int, help="Engine physics speedup factor")
    parser.add_argument("--max_episode_steps", default=1000, type=int, help="Force reset after N steps")
    parser.add_argument("--deterministic", action="store_true", default=True, help="Use deterministic policy actions")
    return parser.parse_args()


def main():
    args = parse_args()
    model_zip = pathlib.Path(args.model_path).resolve()

    if not model_zip.exists():
        raise FileNotFoundError(f"Model file not found: {model_zip}")

    print(f"[1/3] Launching Godot Environment ({'In-Editor' if args.env_path is None else args.env_path})...")
    raw_env = StableBaselinesGodotEnv(
        env_path=args.env_path,
        show_window=True,
        seed=args.seed,
        n_parallel=1,
        speedup=args.speedup,
    )

    env = VecMonitor(EpisodeMetrics(raw_env))

    print("[2/3] Configuring Normalization Wrapper...")
    print(f"[3/3] Loading Model weights from: {model_zip.name}...")
    try:
        env = load_normalized_env(model_zip, env, training=False)
        model = PPO.load(model_zip, env=env)
    except Exception as e:
        print(f"\n[ERROR] Failed to load policy weights: {e}")
        print("Tip: If you changed observation dimensions in Godot, you need to retrain a new model.")
        raw_env.close()
        return

    print("\n=======================================================")
    print("  Swarm Inference Running (Press Ctrl+C to stop)       ")
    print("=======================================================\n")

    target_frame_duration = 1.0 / max(1, args.fps)
    step_count = 0
    obs = env.reset()

    try:
        while True:
            start_time = time.time()

            action, _ = model.predict(obs, deterministic=args.deterministic)
            obs, rewards, dones, infos = env.step(action)
            step_count += 1

            # Check if any sub-environment reached terminal state
            is_done = dones[0] if isinstance(dones, (list, np.ndarray)) else dones
            if is_done or step_count >= args.max_episode_steps:
                info = infos[0]
                reason = info.get("termination_reason", "Unspecified") if is_done else "Replay step limit"
                summary = f"[Replay] {reason} | {step_count} steps"
                if is_done and info["patrol_heat_score"] > 0:
                    summary += f" | heat {info['patrol_heat_score']:.1f} ({info['patrol_heat_pct']:.2f}%)"
                    summary += f" | mean heat {info['patrol_mean_heat_pct']:.2f}% | mean cold {info['patrol_mean_cold_pct']:.2f}%"
                elif is_done:
                    summary += f" | coverage {info['coverage_pct']:.2f}%"
                print(summary)
                if not is_done or "terminal_observation" not in infos[0]:
                    obs = env.reset()
                step_count = 0

            # Frame rate throttle for smooth visualization
            elapsed = time.time() - start_time
            sleep_time = target_frame_duration - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\nInference stopped by user.")
    finally:
        print("Closing environment...")
        env.close()


if __name__ == "__main__":
    main()
