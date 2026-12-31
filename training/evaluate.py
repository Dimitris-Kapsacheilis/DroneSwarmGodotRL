import argparse
import csv
import json
import time
import multiprocessing
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from collections import defaultdict
from copy import copy
from pathlib import Path
from statistics import mean

import numpy as np
import psutil
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.utils import set_random_seed
from stable_baselines3.common.utils import check_for_correct_spaces

from checkpoints import load_normalized_env
from contracts import make_contract, validate_contract
from benchmark import apply_manifest, comparison_pairs, coverage_report, paired_rows, paired_statistics
from contracts import sha256_file
from diagnostics import ACTION_COUNTS, ROUTE_METRICS
from patrol_eval import ScriptedSweep, fixed_window_scores, patrol_report
from coverage_sweep import BoustrophedonCoverage
from run_records import append_settings, create_run, read_settings
from train_sb3 import (
    ACTION_METRICS, CATEGORICAL_MODES, ENV_OPTIONS, METRIC_NAMES, add_bridge_options, add_geometry_options, add_heat_options,
    open_environment, validate_heat_options, validate_trajectory_checkpoint,
)


SAVED_OPTIONS = {"nfz_count": "no_fly_zones", "mpc_prediction_horizon": "trajectory_waypoints", "mpc_execution_steps": "trajectory_execution_waypoints",
                 "drone_count": "agent_count"}
LEGACY_PATROL_WEIGHTS = {
    "patrol_heat_reward_weight": 100.0,
    "patrol_team_gain_reward_weight": 0.0,
    "patrol_drone_gain_reward_weight": 0.0,
    "patrol_revisit_reward_weight": 0.0,
}


def apply_recorded_options(args, world):
    for option in (*ENV_OPTIONS, "speedup", "action_repeat", "macro_actions"):
        if option not in ("scenario", "route_seed") and getattr(args, option, None) is None:
            key = "simulation_speed" if option == "speedup" else SAVED_OPTIONS.get(option, option)
            value = world.get(key, LEGACY_PATROL_WEIGHTS.get(option))
            if option == "forest_extent" and value is None:
                value = {(24, 24, 24): "compact", (36, 24, 36): "wide",
                         (30, 30, 30): "standard"}.get(tuple(world.get("grid_size", ())))
            if option == "wind_mps" and (value is None or value < 0):
                continue
            if option == "drone_airspeed_mps" and value is None and "flight_speed" in world:
                value = world["flight_speed"] / world.get("world_units_per_meter", 1.0)
            if option == "domain_profile_file" and (not value or getattr(args, "domain_randomization", None) is False):
                continue
            if option == "coverage_reward_total" and value is not None and value < 0:
                value = None
            setattr(args, option, value)
    if args.collision_penalty is None:
        penalties = [world.get(key) for key in ("nfz_violation_penalty", "obstacle_collision_penalty", "teammate_collision_penalty")]
        if penalties[0] is not None and penalties.count(penalties[0]) == len(penalties):
            args.collision_penalty = penalties[0]


def predict_actions(model, obs, ready, action_space, deterministic):
    if ready is None:
        return model.predict(obs, deterministic=deterministic)[0]
    actions = np.zeros((len(ready), *action_space.shape), dtype=action_space.dtype)
    if ready.any():
        actions[ready] = model.predict({key: value[ready] for key, value in obs.items()},
                                       deterministic=deterministic)[0]
    return actions


def random_trajectory(observations, horizon, rng):
    """Use the same boundary constraints and retained prefix as the learned actor."""
    axes = np.eye(3, dtype=int)
    directions = np.stack((axes, -axes), axis=1).reshape(6, 3)
    plan = observations[:, -4*horizon:].reshape(len(observations), horizon, 4)
    room = np.rint(observations[:, -4*horizon-6:-4*horizon] * horizon)
    offset = np.zeros((len(plan), 3), dtype=int)
    actions = np.empty((len(plan), horizon), dtype=np.int64)
    for i in range(horizon):
        scores = rng.random((len(plan), 6))
        scores[offset @ directions.T >= room] = -1
        retained = (plan[:, i, :3] @ directions.T).argmax(1)
        actions[:, i] = np.where(plan[:, i, 3] > 0.5, retained, scores.argmax(1))
        offset += directions[actions[:, i]]
    return actions


def heuristic_trajectory(observations, horizon, rng, peer_capacity=0):
    """Choose the first free step from observed neighbors, then extend within bounds."""
    axes = np.eye(3, dtype=int)
    directions = np.stack((axes, -axes), axis=1).reshape(6, 3)
    plan = observations[:, -4*horizon:].reshape(len(observations), horizon, 4)
    room = np.rint(observations[:, -4*horizon-6:-4*horizon] * horizon)
    end = -4*horizon-6-peer_capacity
    neighbors = observations[:, end-12:end].reshape(-1, 6, 2)
    offset = np.zeros((len(plan), 3), dtype=int)
    actions = np.empty((len(plan), horizon), dtype=np.int64)
    previous = np.full(len(plan), -1)
    free_started = np.zeros(len(plan), dtype=bool)
    for i in range(horizon):
        fixed = plan[:, i, 3] > 0.5
        retained = (plan[:, i, :3] @ directions.T).argmax(1)
        scores = rng.uniform(0, 0.15, (len(plan), 6))
        first_free = ~free_started & ~fixed
        scores[first_free] += 2 * neighbors[first_free, :, 0] + neighbors[first_free, :, 1]
        for token in range(6):
            scores[previous == (token ^ 1), token] -= 0.5
        blocked = offset @ directions.T >= room
        scores[blocked] = -1e9
        chosen = np.where(fixed, retained, scores.argmax(1))
        actions[:, i] = chosen
        offset += directions[chosen]
        previous = chosen
        free_started |= ~fixed
    return actions


def route_reference(observations, horizon, settings, rng):
    """Track the observed beacon or slot using only the policy observation."""
    capacity = settings.get("peer_capacity", 0) if settings.get("graph_observations") else 0
    end = -4 * horizon - 18 - capacity
    mission = observations[:, end-12:end]
    fallback = heuristic_trajectory(observations, horizon, rng, capacity)
    axes = np.eye(3, dtype=int)
    directions = np.stack((axes, -axes), axis=1).reshape(6, 3)
    plan = observations[:, -4*horizon:].reshape(-1, horizon, 4)
    room = np.rint(observations[:, -4*horizon-6:-4*horizon] * horizon)
    offset = np.zeros((len(plan), 3), dtype=int)
    target = mission[:, :3] * settings["observation_distance_scale"] / settings["cell_size"]
    active = mission[:, 6] > 0.5
    result = fallback.copy()
    for step in range(horizon):
        desired = target - offset
        if settings["mission"] == "following":
            band = settings["mission_parameters"]
            distance = np.linalg.norm(desired, axis=1)
            near = distance < band["band_min"] / settings["cell_size"]
            in_band = (~near) & (distance <= band["band_max"] / settings["cell_size"])
            desired[near] *= -1
            desired[in_band] = np.cross(desired[in_band], np.array([0, 1, 0]))
        scores = desired @ directions.T
        scores[offset @ directions.T >= room] = -1e9
        retained = plan[:, step, :3] @ directions.T
        fixed = plan[:, step, 3] > 0.5
        choice = np.where(fixed, retained.argmax(1), np.where(active, scores.argmax(1), fallback[:, step]))
        result[:, step] = choice
        offset += directions[choice]
    return result


def evaluate_scenario(args, model, checkpoint=None, baseline="idle"):
    from coverage_timing import CoverageTiming
    timing = CoverageTiming() if args.mission == "coverage" else None
    if timing:
        args = copy(args)
        args.coverage_timing = True
    results = []
    started = time.perf_counter()
    inference_seconds = 0.0
    inference_agents = 0
    # Trajectory has no hold token. The idle reference uses a zero local offset.
    if model is None and baseline == "idle" and (args.action_mode or "trajectory") == "trajectory":
        args = copy(args)
        args.action_mode = "local_step"
    trace_path = getattr(args, "trace_path", None)
    trace_context = Path(trace_path).open("a", encoding="utf-8") if trace_path else nullcontext(None)
    reward_path = getattr(args, "reward_trace_path", None)
    reward_context = Path(reward_path).open("a", encoding="utf-8", newline="") if reward_path else nullcontext(None)
    with trace_context as trace, reward_context as reward_file, open_environment(args) as env:
        reward_writer = csv.writer(reward_file) if reward_file else None
        if reward_writer and reward_file.tell() == 0:
            reward_writer.writerow(["policy", "seed", "episode", "tick", "drone", "reward"])
        settings = env.venv.get_run_settings()[0]
        if args.mission == "patrol" and not settings.get("patrol_revisit_seconds"):
            raise RuntimeError("The Godot build does not provide patrol revisit metrics. Re-export the current project.")
        if bool(settings.get("macro_actions")) != args.macro_actions:
            raise RuntimeError("The simulation did not apply the requested decision mode.")
        categorical_count = CATEGORICAL_MODES.get(settings.get("action_mode"))
        if model is not None:
            current = make_contract([settings], env.observation_space["obs"].shape, env.action_space,
                                    identify_source=False)
            saved = getattr(model, "simulator_contract", None)
            if getattr(args, "forest_suite", False) and saved and saved.get("interfaces"):
                # The suite uses one evaluation reward scale for every checkpoint.
                # Preserve all observation, action and physics contract checks.
                saved = {**saved, "interfaces": [
                    {**interface, "teammate_collision_penalty": current["interfaces"][0]["teammate_collision_penalty"]}
                    for interface in saved["interfaces"]
                ]}
            if getattr(args, "explicit_domain_randomization", False) and saved and saved.get("interfaces"):
                # Explicit distribution shifts are evaluation experiments, not resumes.
                saved = {**saved, "interfaces": [
                    {**item, "domain_randomization_version": current["interfaces"][0]["domain_randomization_version"]}
                    for item in saved["interfaces"]]}
            if saved is not None or not getattr(args, "legacy_contract", False):
                if getattr(args, "explicit_adjacent_safety", False) and saved and saved.get("interfaces"):
                    saved = {**saved, "interfaces": [
                        {**item, "adjacent_safety": settings.get("adjacent_safety", "legacy"),
                         "adjacent_geometry_version": settings.get("adjacent_geometry_version", "legacy")}
                        for item in saved["interfaces"]]}
                validate_contract(saved, current, allow_render_speed=args.viz)
            env = load_normalized_env(checkpoint, env, training=False)
            check_for_correct_spaces(env, model.observation_space, model.action_space)
            if settings.get("action_mode") == "trajectory":
                validate_trajectory_checkpoint(model, env)
            set_random_seed(args.policy_seed)
        obs = env.reset()
        rng = np.random.default_rng(args.seed)
        sweep = ScriptedSweep(settings, env.num_envs, rng) if baseline == "sweep" else None
        boustrophedon = BoustrophedonCoverage(settings, env.num_envs) if baseline == "boustrophedon" else None
        episode_reward = np.zeros(env.num_envs)
        ready = np.ones(env.num_envs, dtype=bool) if args.macro_actions else None
        for _ in range(args.episodes * args.max_episode_timesteps):
            if model is not None:
                predict_start = time.perf_counter()
                action = predict_actions(model, obs, ready, env.action_space, not args.stochastic)
                inference_seconds += time.perf_counter() - predict_start
                inference_agents += env.num_envs if ready is None else int(ready.sum())
            elif sweep is not None:
                action = sweep.actions(obs, ready, env.action_space)
            elif boustrophedon is not None:
                action = boustrophedon.actions(obs, ready, env.action_space)
            elif baseline in ("random", "heuristic", "reference"):
                count = env.num_envs if ready is None else int(ready.sum())
                shape = (count, *env.action_space.shape)
                if settings.get("action_mode") == "trajectory":
                    states = obs["obs"] if ready is None else obs["obs"][ready]
                    if baseline == "reference":
                        action = route_reference(states, shape[1], settings, rng)
                    elif baseline == "heuristic":
                        capacity = settings.get("peer_capacity", 0) if settings.get("graph_observations") else 0
                        action = heuristic_trajectory(states, shape[1], rng, capacity)
                    else:
                        action = random_trajectory(states, shape[1], rng)
                elif categorical_count is not None:
                    action = rng.integers(0, categorical_count, size=shape, dtype=np.int64)
                else:
                    action = rng.uniform(-1, 1, size=shape).astype(np.float32)
                if ready is not None:
                    packed = np.zeros((env.num_envs, *env.action_space.shape), dtype=env.action_space.dtype)
                    packed[ready] = action
                    action = packed
            elif categorical_count is not None:
                action = np.full((env.num_envs, *env.action_space.shape), 6, dtype=np.int64)
            elif settings.get("action_mode") == "local_step":
                action = np.zeros((env.num_envs, 3), dtype=np.float32)
            else:
                raise ValueError("No idle command for the requested action mode")
            before = obs
            obs, rewards, dones, infos = env.step(action)
            if reward_writer:
                reward_writer.writerows((checkpoint or baseline, args.seed, len(results) + 1, _, i, float(r))
                                        for i, r in enumerate(rewards))
            if trace:
                following = np.stack([
                    info["terminal_observation"]["obs"] if done else obs["obs"][i]
                    for i, (done, info) in enumerate(zip(dones, infos))
                ])
                record = {
                    "scenario": args.scenario, "seed": args.seed, "policy": checkpoint or baseline,
                    "schema": settings["observation_schema"], "episode": len(results) + 1, "tick": _,
                    "ready": ready.tolist() if ready is not None else None,
                    "observation": before["obs"].tolist(), "policy_output": action.tolist(),
                    "next_observation": following.tolist(), "done": dones.tolist(),
                    "reward": rewards.tolist(),
                }
                if settings.get("action_mode") == "trajectory":
                    scale = np.asarray(settings["grid_size"]) * settings["cell_size"]
                    record["measured_displacement"] = ((following[:, :3] - before["obs"][:, :3]) * scale).tolist()
                    busy = settings["peer_plan_offset"] + 4 * settings["trajectory_waypoints"] * settings["peer_capacity"]
                    record["next_busy_and_target"] = following[:, busy:busy+4].tolist()
                trace.write(json.dumps(record) + "\n")
            if timing:
                counts = infos[0].get("coverage_timing_counts")
                if counts is None:
                    raise RuntimeError("Simulator does not provide coverage timing counts")
                timing.observe(int(infos[0].get("episode_timesteps", _ + 1)) if dones.all() else
                               getattr(timing, "tick", 0) + 1, *counts)
                timing.tick = getattr(timing, "tick", 0) + 1
            episode_reward += rewards
            if ready is not None:
                ready = np.array([info["decision_ready"] for info in infos], dtype=bool) | dones
            if not dones.all():
                continue
            info = infos[0]
            if info.get("joint_trace"):
                with (Path(args.joint_trace_path).open("a", encoding="utf-8") if getattr(args, "joint_trace_path", None) else nullcontext()) as trace_file:
                    if trace_file:
                        trace_file.write(json.dumps({"seed": args.seed, "episode": len(results) + 1,
                                                     "events": json.loads(info["joint_trace"])}) + "\n")
            for key in ("layout_hash", "start_state_hash"):
                if not info.get(key) or any(agent.get(key) != info[key] for agent in infos):
                    raise RuntimeError(f"Missing or inconsistent {key} in terminal information.")
            metrics = {name: info[name] for name in METRIC_NAMES}
            metrics["battery_min_ratio"] = min(agent["battery_min_ratio"] for agent in infos)
            metrics["battery_reserve_breached"] = any(agent["battery_reserve_breached"] for agent in infos)
            for name in ("hit_nfz", "hit_obstacle", "hit_teammate"):
                metrics[name] = any(agent[name] for agent in infos)
            metrics["hit_wildlife"] = any(agent["hit_wildlife"] for agent in infos)
            metrics["wildlife_proximity_samples"] = sum(agent["wildlife_proximity_samples"] for agent in infos)
            metrics["wildlife_min_clearance"] = min(
                (agent["wildlife_min_clearance"] for agent in infos if agent["wildlife_min_clearance"] >= 0), default=-1)
            metrics["hit_moving_obstacle"] = any(agent["hit_moving_obstacle"] for agent in infos)
            metrics["moving_obstacle_proximity_samples"] = sum(agent["moving_obstacle_proximity_samples"] for agent in infos)
            metrics["moving_obstacle_min_clearance"] = min(
                (agent["moving_obstacle_min_clearance"] for agent in infos if agent["moving_obstacle_min_clearance"] >= 0), default=-1)
            for name in dict.fromkeys((*ACTION_METRICS, *ACTION_COUNTS)):
                metrics[name] = mean(agent[name] for agent in infos)
            metrics["patrol_drone_heat_gain"] = mean(agent["patrol_drone_heat_gain"] for agent in infos)
            metrics["drone_distance"] = mean(agent["drone_distance"] for agent in infos)
            if args.mission == "patrol":
                metrics.update(fixed_window_scores(metrics, args.max_episode_timesteps))
            timing_metrics = timing.result(int(info.get("episode_timesteps", timing.tick)),
                                           settings["action_repeat"] * settings["simulation_speed"] / settings["physics_ticks_per_second"]) if timing else {}
            results.append({
                **metrics,
                **timing_metrics,
                "training_safety_mode": (getattr(model, "simulator_contract", None) or {}).get("interfaces", [{}])[0].get("adjacent_safety", "legacy") if model else "none",
                "collision_event": json.dumps(info.get("collision_event", {})),
                "domain_episode_record": info.get("domain_episode_record", ""),
                "domain_geometry_record": info.get("domain_geometry_record", ""),
                "domain_diagnostics": info.get("domain_diagnostics", ""),
                "recovery_outcome": info.get("recovery_outcome", ""),
                "recovery_ticks": info.get("recovery_ticks", 0),
                "recovery_moves": info.get("recovery_moves", 0),
                "command_acknowledgments": json.dumps([
                    {"timeline": agent.get("timed_command_timeline", {}), "counts": agent.get("timed_command_ack_counts", {}), "last": agent.get("timed_command_last_ack", {}), "received": agent.get("timed_command_received_ack", {}),
                     "return_delivered": agent.get("timed_ack_delivered", 0), "return_lost": agent.get("timed_ack_lost", 0),
                     "return_pending": agent.get("timed_ack_pending", 0), "return_timeouts": agent.get("timed_ack_timeouts", 0)}
                    for agent in infos
                ]),
                **{key: sum(agent.get(key, 0) for agent in infos) for key in
                   ("timed_command_drops", "timed_command_expirations", "timed_command_deliveries", "motion_safety_interventions")},
                "policy_seed": args.policy_seed,
                "evaluation_safety_mode": settings.get("adjacent_safety", "legacy"),
                **{k: v for k, v in info.items() if k.startswith("joint_") and isinstance(v, (int, float))},
                "scenario": args.scenario,
                "seed": args.seed,
                "episode": len(results) + 1,
                "layout_hash": info["layout_hash"],
                "start_state_hash": info["start_state_hash"],
                "per_drone_metrics": json.dumps([
                    {key: agent.get(key) for key in (*ACTION_COUNTS, "patrol_drone_heat_gain", "drone_distance", "joint_denials", "joint_denial_streak", "joint_max_denial_streak")} for agent in infos
                ]),
                "termination_reason": info.get("termination_reason", "Unspecified"),
                "time_limit": info.get("TimeLimit.truncated", False),
                "mean_drone_return": float(episode_reward.mean()),
            })
            if timing:
                timing = CoverageTiming()
            episode_reward.fill(0)
            if sweep is not None:
                sweep.reset()
            if boustrophedon is not None:
                boustrophedon.reset()
            if len(results) >= args.episodes:
                break
    if len(results) != args.episodes:
        raise RuntimeError("The simulation did not finish the expected episodes. Re-export the current project.")
    summary = {key: mean(row[key] for row in results) for key in results[0]
               if all(isinstance(row.get(key), (int, float)) for row in results) and key not in ("termination_reason", "layout_hash", "start_state_hash", "scenario", "seed", "episode",
                              "per_drone_metrics", "training_safety_mode", "evaluation_safety_mode")}
    policy_label = baseline if model is None else "PPO sampled" if args.stochastic else "PPO deterministic"
    mission_score = (
        f"window heat {summary['patrol_window_heat_pct']:.2f}%, window cold {summary['patrol_window_cold_pct']:.2f}%, "
        f"revisited {summary['patrol_revisited_pct']:.2f}%"
        if args.mission == "patrol" else f"contact {summary['contact_fraction']:.2%}" if args.mission == "following"
        else f"slot RMS {summary['formation_rms']:.2f}" if args.mission == "formation"
        else f"coverage {summary['coverage_pct']:.2f}%"
    )
    print(f"[Eval] {args.scenario} seed {args.seed} | {policy_label} | {mission_score} | "
          f"episode ticks {summary['episode_timesteps']:.0f} | "
          f"moves started {summary['started_move_pct']:.1f}% | "
          f"ended: {', '.join(sorted({row['termination_reason'] for row in results}))}")
    return {"settings": settings, "episodes": results, "mean": summary, "performance": {
        "wall_seconds": time.perf_counter() - started,
        "inference_seconds_per_decision": inference_seconds / inference_agents if inference_agents else None,
        "process_rss_bytes": psutil.Process().memory_info().rss,
        "parameter_count": sum(p.numel() for p in model.policy.parameters()) if model else 0,
    }}


def record_episodes(path, label, model, trial, episodes, decisions=None):
    digest = sha256_file(model) if model else ""
    with path.open("a", encoding="utf-8", newline="") as file:
        for number, row in enumerate(episodes, 1):
            entry = {"scenario": trial.scenario, "seed": trial.seed, "episode": number,
                     "policy": label, "checkpoint": model or "",
                     "checkpoint_sha256": digest,
                     "checkpoint_decisions": decisions if model else "",
                     "inference": ("sampled" if trial.stochastic else "deterministic") if model else "reference",
                     "nfz_training": trial.nfz_training, **row}
            writer = csv.DictWriter(file, fieldnames=entry)
            if file.tell() == 0:
                writer.writeheader()
            writer.writerow(entry)


def aggregate(episodes):
    fields = ("mean_drone_return", "patrol_mean_heat_pct", "patrol_mean_cold_pct", "coverage_pct",
              "episode_timesteps", "simulated_seconds", "time_limit", "is_success", "battery_depleted",
              "hit_nfz", "hit_obstacle", "hit_teammate", "hit_wildlife", "wildlife_proximity_samples", "static_rejections", "dynamic_rejections",
              "rejected_moves", "safety_aborts", "started_moves", "policy_decisions",
              "patrol_team_heat_gain", "patrol_drone_heat_gain", "patrol_revisit_events", "patrol_revisited_pct",
              *ROUTE_METRICS,
              "patrol_window_heat_pct", "patrol_window_cold_pct")
    return {"episodes": len(episodes), **{key: mean(row[key] for row in episodes) for key in fields if key in episodes[0]}}


def init_evaluation_worker(ports):
    global worker_port, worker_models
    worker_port = ports.get()
    worker_models = {}
    torch.set_num_threads(1)


def evaluate_forest_job(job):
    trial, policies = job
    trial.port = worker_port
    print(f"[Worker {worker_port}] forest seed {trial.seed} started", flush=True)
    results = []
    for policy_name, path in policies:
        if path and path not in worker_models:
            worker_models[path] = PPO.load(path, device="cpu")
        model = worker_models[path] if path else None
        result = evaluate_scenario(trial, model, path, policy_name)
        if model:
            for row in result["episodes"]:
                row["checkpoint_decisions"] = model.num_timesteps
        results.append(result)
    print(f"[Worker {worker_port}] forest seed {trial.seed} complete", flush=True)
    return results


def main():
    parser = argparse.ArgumentParser(description="Evaluate a policy on seeded swarm scenarios.")
    executable = parser.add_mutually_exclusive_group(required=True)
    executable.add_argument("--godot_path")
    executable.add_argument("--env_path")
    policy = parser.add_mutually_exclusive_group(required=True)
    policy.add_argument("--model", nargs="+", help="One or more trusted SB3 checkpoints to compare.")
    policy.add_argument("--idle", action="store_true")
    policy.add_argument("--random", action="store_true", help="Evaluate a seeded uniform random policy.")
    policy.add_argument("--sweep", action="store_true", help="Evaluate the scripted cold-seeking sweep reference.")
    policy.add_argument("--boustrophedon", action="store_true", help="Evaluate the 3D coverage sweep reference.")
    policy.add_argument("--heuristic", action="store_true", help="Evaluate the observation-only trajectory reference.")
    policy.add_argument("--reference", action="store_true", help="Evaluate the route mission reference.")
    parser.add_argument("--compare_idle", action="store_true", help="Evaluate a checkpoint and idle reference on the same trials.")
    parser.add_argument("--compare_random", action="store_true", help="Evaluate a seeded random reference on the same trials.")
    parser.add_argument("--compare_sweep", action="store_true", help="Evaluate the scripted sweep alongside a checkpoint.")
    parser.add_argument("--compare_boustrophedon", action="store_true")
    parser.add_argument("--compare_heuristic", action="store_true")
    parser.add_argument("--compare_reference", action="store_true")
    parser.add_argument("--joint_trace_limit", type=int, default=0, help="Bounded joint events per episode; written to the evaluation directory.")
    parser.add_argument("--policy_seed", type=int, default=19213, help="Independent policy sampling seed.")
    parser.add_argument("--stochastic", action="store_true", help="Sample the policy instead of using deterministic actions.")
    parser.add_argument("--legacy_contract", action="store_true",
                        help="Replay unversioned checkpoints without verified simulator provenance.")
    parser.add_argument("--match_run", type=Path, help="Reuse effective settings from a training run directory.")
    parser.add_argument("--mission", choices=("coverage", "patrol", "following", "formation"))
    parser.add_argument("--sensor_shape", choices=("auto", "legacy", "box", "cone"))
    parser.add_argument("--macro_actions", action="store_true", default=None)
    add_heat_options(parser)
    add_geometry_options(parser)
    add_bridge_options(parser)
    parser.add_argument("--scenarios", choices=("open", "standard", "cluttered", "forest"), nargs="+")
    parser.add_argument("--seeds", type=int, nargs="+")
    parser.add_argument("--episodes", type=int)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--forest_suite", action="store_true", help="Compare on the fixed 100-map forest coverage suite.")
    parser.add_argument("--forest_profiles", type=int, nargs="+", help="Evaluate selected forest profile IDs (0–99) for diagnostics.")
    parser.add_argument("--workers", type=int, default=1, help="Concurrent forest suite workers (default: 1).")
    parser.add_argument("--split", choices=("selection", "final"))
    parser.add_argument("--max_episode_timesteps", type=int)
    parser.add_argument("--action_repeat", type=int)
    parser.add_argument("--speedup", type=int)
    parser.add_argument("--port", type=int, default=11008)
    parser.add_argument("--viz", action="store_true")
    parser.add_argument("--trace", action="store_true", help="Write local observation/action replay traces.")
    parser.add_argument("--plots", action="store_true", help="Save episode and cumulative reward plots.")
    parser.set_defaults(n_parallel=1, scenario=None)
    args = parser.parse_args()
    args.explicit_domain_randomization = args.domain_randomization is not None
    explicit_profile = args.domain_profile_file is not None
    if args.workers < 1 or args.workers > 100 or args.port < 1024 or args.port + args.workers - 1 > 65535:
        parser.error("Workers must be 1–100 and their consecutive ports must be in 1024–65535")
    if args.workers > 1 and (not args.forest_suite or args.viz or args.trace or args.plots or args.joint_trace_limit or args.airsim_bridge):
        parser.error("Parallel workers require --forest_suite and do not support visualization, traces, plots or AirSim")
    if args.forest_profiles and not args.forest_suite:
        parser.error("--forest_profiles requires --forest_suite")
    try:
        manifest = apply_manifest(args)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    if args.seeds is None:
        args.seeds = [101, 202]
    if args.episodes is None:
        args.episodes = 2
    args.explicit_adjacent_safety = args.adjacent_safety is not None
    if args.match_run:
        try:
            worlds = read_settings(args.match_run / "parameters.txt", "Godot").get("worlds", [])
            if not worlds:
                parser.error("--match_run needs a training record with effective Godot world settings")
            apply_recorded_options(args, worlds[0])
            if not explicit_profile and args.domain_profile_file:
                from domain_profile import validate_profile
                try:
                    actual_hash = validate_profile(args.domain_profile_file)
                except (OSError, ValueError, TypeError) as error:
                    parser.error(str(error))
                if actual_hash != worlds[0].get("domain_profile_sha256", ""):
                    parser.error("Recorded empirical profile has changed; supply an explicit profile for a new experiment")

            if args.scenarios is None and worlds[0].get("scenario"):
                args.scenarios = [worlds[0]["scenario"]]
        except (OSError, ValueError) as error:
            parser.error(f"Cannot read run settings: {error}")
    forest_suite = None
    if args.forest_suite:
        if args.manifest or args.split or args.forest_profile is not None:
            parser.error("--forest_suite cannot be combined with --manifest, --split or --forest_profile")
        forest_suite = json.loads((Path(__file__).parent / "experiments/forest_coverage_100_v2.json").read_text(encoding="utf-8"))
        if args.forest_profiles:
            ids = set(args.forest_profiles)
            if len(ids) != len(args.forest_profiles) or not ids <= set(range(100)):
                parser.error("Forest profile IDs must be unique and in 0–99")
            forest_suite["profiles"] = [p for p in forest_suite["profiles"] if p["id"] in ids]
        if args.mission not in (None, "coverage"):
            parser.error("--forest_suite requires coverage")
        args.mission = "coverage"
        args.scenarios = ["forest"]
        args.seeds = [p["seed"] for p in forest_suite["profiles"]]
        args.episodes = 1
        args.nfz_count = 0
        args.nfz_training = "block"
        args.max_episode_timesteps = forest_suite["max_episode_timesteps"]
        args.action_repeat = forest_suite["action_repeat"]
    if args.mission is None:
        parser.error("Provide --mission or --match_run")
    if args.scenarios is None:
        args.scenarios = ["open", "standard", "cluttered"]
    for key, default in (("max_episode_timesteps", 1200), ("action_repeat", 1), ("speedup", 4), ("nfz_training", "block")):
        if getattr(args, key) is None:
            setattr(args, key, default)
    if min(args.episodes, args.max_episode_timesteps, args.action_repeat, args.speedup) < 1:
        parser.error("Episode count, episode cap, action repeat, and speedup must be positive")
    validate_heat_options(parser, args)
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
        from domain_profile import validate_profile
        if not args.domain_randomization or args.domain_severity not in (None, 1.0):
            parser.error("Empirical profiles require domain randomization and severity 1")
        try:
            validate_profile(args.domain_profile_file)
        except (OSError, ValueError, TypeError) as error:
            parser.error(str(error))
    if args.domain_severity is not None and not 0 <= args.domain_severity <= 1.5:
        parser.error("--domain_severity must be between 0 and 1.5")
    if args.domain_clean_fraction is not None and not 0 <= args.domain_clean_fraction <= 1:
        parser.error("--domain_clean_fraction must be between 0 and 1")
    if args.compare_idle and not args.model:
        parser.error("--compare_idle requires --model")
    if args.compare_random and not (args.model or args.idle):
        parser.error("--compare_random requires --model or --idle")
    if args.compare_sweep and not args.model:
        parser.error("--compare_sweep requires --model")
    if args.compare_boustrophedon and not args.model:
        parser.error("--compare_boustrophedon requires --model")
    if (args.boustrophedon or args.compare_boustrophedon) and (args.mission != "coverage" or args.action_mode != "adjacent26"):
        parser.error("Boustrophedon requires coverage with adjacent26 actions")
    if args.compare_heuristic and not args.model:
        parser.error("--compare_heuristic requires --model")
    if args.compare_reference and not args.model:
        parser.error("--compare_reference requires --model")
    if (args.reference or args.compare_reference) and (
        args.mission not in ("following", "formation") or args.action_mode != "trajectory"
    ):
        parser.error("The route reference requires following or formation with trajectory actions")
    if (args.heuristic or args.compare_heuristic) and args.action_mode != "trajectory":
        parser.error("The heuristic reference requires --action_mode trajectory or a matching run")
    if (args.sweep or args.compare_sweep) and (args.mission != "patrol" or args.action_mode not in {"discrete", "bounded_routes"}):
        parser.error("The sweep reference requires patrol with --action_mode bounded_routes or discrete")
    if args.stochastic and not args.model:
        parser.error("--stochastic requires --model")
    torch.set_num_threads(1)
    models = [(str(Path(path).resolve()), PPO.load(path, device="cpu")) for path in (args.model or [])]
    if args.macro_actions is None:
        args.macro_actions = any(getattr(model, "uses_macro_actions", False) for _, model in models)
    if any(getattr(model, "uses_macro_actions", False) != args.macro_actions for _, model in models):
        parser.error("All checkpoints must use the same decision mode as the evaluation environment")
    directory, record = create_run("training/runs/evaluation", args.mission, args)
    args.joint_trace_path = directory / "joint_events.jsonl" if args.joint_trace_limit else None
    args.trace_path = directory / "trace.jsonl" if args.trace else None
    args.reward_trace_path = directory / "reward_ticks.csv" if args.plots else None
    if manifest:
        (directory / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    if forest_suite:
        (directory / "forest_suite.json").write_text(json.dumps(forest_suite, indent=2) + "\n", encoding="utf-8")
    forest_profiles = {p["seed"]: p["id"] for p in forest_suite["profiles"]} if forest_suite else {}
    report = directory / "results.txt"
    episode_csv = directory / "episodes.csv"
    primary = "PPO sampled" if args.stochastic else "PPO deterministic"
    trials = [(f"{primary}: {Path(path).parent.name}/{Path(path).name}", path, model) for path, model in models]
    if args.idle or args.compare_idle:
        trials.append(("idle", None, None))
    if args.random or args.compare_random:
        trials.append(("random", None, None))
    if args.sweep or args.compare_sweep:
        trials.append(("sweep", None, None))
    if args.boustrophedon or args.compare_boustrophedon:
        trials.append(("boustrophedon", None, None))
    if args.heuristic or args.compare_heuristic:
        trials.append(("heuristic", None, None))
    if args.reference or args.compare_reference:
        trials.append(("reference", None, None))
    totals = defaultdict(list)
    pool = None
    if args.workers > 1:
        context = multiprocessing.get_context("spawn")
        ports = context.Queue()
        for port in range(args.port, args.port + args.workers):
            ports.put(port)
        pool = ProcessPoolExecutor(max_workers=args.workers, mp_context=context,
                                   initializer=init_evaluation_worker, initargs=(ports,))
        jobs = []
        for scenario in args.scenarios:
            for seed in args.seeds:
                trial = copy(args)
                trial.scenario, trial.seed, trial.forest_profile = scenario, seed, forest_profiles[seed]
                jobs.append((trial, [(name, path) for name, path, _ in trials]))
        parallel_results = iter(pool.map(evaluate_forest_job, jobs))
    try:
        for scenario in args.scenarios:
            for seed in args.seeds:
                trial = copy(args)
                trial.scenario = scenario
                trial.seed = seed
                if forest_suite:
                    trial.forest_profile = forest_profiles[seed]
                label = f"{scenario}, seed {seed}"
                results = []
                parallel_trial = next(parallel_results) if pool else None
                for index, (policy_name, path, model) in enumerate(trials):
                    if path:
                        print(f"[Checkpoint] {path}", flush=True)
                    result = parallel_trial[index] if pool else evaluate_scenario(trial, model, path, policy_name)
                    if model:
                        for row in result["episodes"]:
                            row["checkpoint_decisions"] = model.num_timesteps
                    append_settings(report, f"{label} / {path or policy_name}", result)
                    record_episodes(episode_csv, policy_name, path, trial, result["episodes"],
                                    model.num_timesteps if model else None)
                    totals[scenario, path or policy_name].extend(result["episodes"])
                    results.append(result)
                for result in results[1:]:
                    paired_rows(result["episodes"], results[0]["episodes"])
                for (policy_name, path, _), result in zip(trials, results):
                    if path is None:
                        continue
                    for (reference, reference_path, _), comparison in zip(trials, results):
                        if reference_path is None:
                            append_settings(report, f"{label} / {path} minus {reference}", {
                                key: value - comparison["mean"][key] for key, value in result["mean"].items()
                            })
    finally:
        if pool:
            pool.shutdown(wait=True, cancel_futures=True)
    for (scenario, policy), episodes in totals.items():
        summary = aggregate(episodes)
        append_settings(directory / "summary.txt", f"{scenario} / {policy}", summary)
    if args.mission == "patrol":
        settings = result["settings"]
        seconds = (args.max_episode_timesteps * settings["action_repeat"] * settings["simulation_speed"] /
                   settings["physics_ticks_per_second"])
        overview = directory / "patrol_report.md"
        overview.write_text(patrol_report(totals, [(name, path or name) for name, path, _ in trials], args.seeds,
                                          seconds, settings["patrol_revisit_seconds"]), encoding="utf-8")
        print(f"Patrol comparison: {overview.resolve()}")
    elif args.mission == "coverage":
        overview = directory / "coverage_report.md"
        overview.write_text(coverage_report(totals, [(name, path or name) for name, path, _ in trials]),
                            encoding="utf-8")
        print(f"Coverage comparison: {overview.resolve()}")
        if forest_suite:
            from forest_benchmark import write_report
            write_report(directory, forest_suite, totals, [(name, path or name) for name, path, _ in trials])
    else:
        fields = ("is_success", "contact_fraction", "distance_error", "longest_loss", "reacquisition_seconds") \
            if args.mission == "following" else ("is_success", "formation_rms", "formation_worst", "formation_time", "minimum_separation")
        overview = directory / f"{args.mission}_report.md"
        lines = [f"# {args.mission.title()} comparison", ""]
        for (scenario, policy), rows in totals.items():
            lines.append(f"- {scenario} / {policy}: " + ", ".join(f"{key} {mean(r[key] for r in rows):.3f}" for key in fields))
        labels = [(name, path or name) for name, path, _ in trials]
        for scenario in args.scenarios:
            for (name, key), (ref_name, ref_key) in comparison_pairs(labels, totals, scenario):
                stats = paired_statistics(totals[scenario, key], totals[scenario, ref_key], "is_success")
                lines.append(f"- {scenario}: {name} vs {ref_name}, {100 * stats['mean_difference']:+.2f} pp success, "
                             f"{stats['wins']}/{stats['ties']}/{stats['losses']} seed wins/ties/losses.")
        overview.write_text("\n".join(lines) + "\n", encoding="utf-8")
    append_settings(record, "Outcome", {"status": "complete", "report": report.resolve()})
    if args.plots:
        from plot_run import plot
        plot(directory)
    print(f"Results: {report.resolve()}")


if __name__ == "__main__":
    main()
