from copy import copy

import json

import numpy as np
import torch
from gymnasium import spaces

from train_sb3 import METRIC_NAMES, build_parser, open_environment
from trajectory_policy import TrajectoryPolicy


def check_episode(args):
    args = copy(args)
    args.action_mode = "local_step"
    with open_environment(args, ("--script", "res://training/tests/short_episode.gd")) as env:
        start = env.reset()["obs"]
        second_reset = env.reset()["obs"]
        assert env.num_envs == 3
        assert start.shape == (3, 114) and np.isfinite(start).all()
        assert env.action_space.shape == (3,)
        assert not np.array_equal(start[:, :3], second_reset[:, :3])

        terminals = 0
        for _ in range(32):
            hold = np.zeros((3, 3), dtype=np.float32)
            obs, rewards, dones, infos = env.step(hold)
            assert np.isfinite(obs["obs"]).all() and np.isfinite(rewards).all()
            if not dones.any():
                np.testing.assert_array_equal(obs["obs"][:, :3], second_reset[:, :3])
                continue

            assert dones.all()
            assert np.all(rewards < 0)
            assert np.all(obs["obs"][:, 7] == 1.0)
            for info in infos:
                assert set(METRIC_NAMES) <= info.keys()
                assert info["battery_depleted"] and not info["is_success"]
                terminal = info["terminal_observation"]["obs"]
                assert terminal.shape == (114,) and terminal[7] == 0.0
            second_reset = obs["obs"]
            terminals += 1
            if terminals == 2:
                return start
        raise AssertionError("Expected two complete episodes without a manual reset")


def check_patrol_time_limit(args):
    patrol = copy(args)
    patrol.action_mode = "local_step"
    patrol.mission = "patrol"
    patrol.sensor_shape = "cone"
    patrol.scenario = "open"
    patrol.max_episode_timesteps = 10
    patrol.mpc_prediction_horizon = 1
    patrol.mpc_execution_steps = 1
    patrol.patrol_heat_reward_weight = 0.0
    patrol.patrol_team_gain_reward_weight = 200.0
    patrol.patrol_drone_gain_reward_weight = 450.0
    with open_environment(patrol) as env:
        obs = env.reset()
        assert env.action_space.shape == (3,) and obs["obs"].shape == (3, 114)
        hold = np.zeros((3, 3), dtype=np.float32)
        returns = np.zeros(env.num_envs)
        for step in range(1, patrol.max_episode_timesteps + 1):
            obs, rewards, dones, infos = env.step(hold)
            returns += rewards
            if step < patrol.max_episode_timesteps:
                assert not dones.any()
        assert dones.all()
        assert np.isclose(sum(info["patrol_drone_heat_gain"] for info in infos), infos[0]["patrol_team_heat_gain"])
        assert infos[0]["patrol_team_heat_gain"] > 0
        expected = [(200.0 * info["patrol_team_heat_gain"] + 450.0 * info["patrol_drone_heat_gain"]) / 27000
                    for info in infos]
        np.testing.assert_allclose(returns, expected, atol=1e-5)
        assert np.all(obs["obs"][:, 6] == 0.0)
        for info in infos:
            assert info["TimeLimit.truncated"]
            assert info["termination_reason"] == "Time limit"
            assert info["episode_timesteps"] == patrol.max_episode_timesteps
            assert info["patrol_heat_pct"] > 0.0
            assert info["patrol_heat_score"] > 0.0
            assert info["simulated_seconds"] > 0.0
            assert info["hold_actions"] == info["policy_decisions"] == patrol.max_episode_timesteps
            assert info["patrol_mean_heat_pct"] > 0.0
            assert 0.0 < info["patrol_mean_cold_pct"] < 100.0
            assert info["terminal_observation"]["obs"][6] > 0.0


def check_motion_feedback(args):
    motion = copy(args)
    motion.action_mode = "discrete"
    motion.mission = "patrol"
    motion.scenario = "open"
    motion.max_episode_timesteps = 8
    motion.mpc_prediction_horizon = 1
    motion.mpc_execution_steps = 1
    with open_environment(motion) as env:
        obs = env.reset()["obs"]
        grid = np.array([30, 30, 30])
        cells = np.floor(obs[:, :3] * grid).astype(int)
        candidate = None
        for direction in np.concatenate((np.eye(3, dtype=int), -np.eye(3, dtype=int))):
            route = cells[0] + np.arange(4)[:, None] * direction
            if (route < 0).any() or (route >= grid).any():
                continue
            if np.linalg.norm(route[:, None] - cells[1:], axis=-1).min() > 5.0:
                candidate = route[-1]
                break
        assert candidate is not None, "The motion fixture needs a clear three-cell segment"
        action = np.full((3, 1), 6, dtype=np.int64)
        action[0] = 2 * np.abs(direction).argmax() + int(direction.sum() < 0)
        next_obs, _, _, _ = env.step(action)
        assert not np.array_equal(obs[0, :3], next_obs["obs"][0, :3])
        assert np.dot(next_obs["obs"][0, 3:6], candidate - cells[0]) > 0.0
        for _ in range(motion.max_episode_timesteps - 1):
            action.fill(6)
            next_obs, _, dones, infos = env.step(action)
        assert dones.all() and infos[0]["busy_action_pct"] > 0.0


def check_trajectory(args):
    trial = copy(args)
    trial.action_mode = "trajectory"
    trial.scenario = "open"
    trial.mission = "patrol"
    trial.macro_actions = True
    trial.action_repeat = 4
    trial.max_episode_timesteps = 4
    trial.mpc_prediction_horizon = 20
    trial.mpc_execution_steps = 3
    script = ("--script", "res://training/tests/short_episode.gd", "--local-step-fixture")
    with open_environment(trial, script) as env:
        np.testing.assert_array_equal(env.action_space.nvec, [6] * 20)
        start = env.reset()["obs"]
        assert start.shape == (3, 443)
        assert not start[:, -80:].any()
        action = np.zeros((3, 20), dtype=np.int64)
        action[0, :3] = [0, 4, 2]  # +X, +Z, +Y
        moved, _, dones, infos = env.step(action)
        assert not dones.any() and infos[0]["decision_ready"]
        obs = moved["obs"]
        np.testing.assert_allclose((obs[0, :3] - start[0, :3]) * 30, [1, 0, 0], atol=1e-5)
        own = obs[0, -80:].reshape(20, 4)
        np.testing.assert_array_equal(own[:2], [[0, 0, 1, 1], [0, 1, 0, 1]])
        np.testing.assert_array_equal(own[2:, 3], [-1] * 17 + [0])
        # Exercise the actual bridge layout with both sampling and PPO replay.
        policy = TrajectoryPolicy(env.observation_space, env.action_space, lambda _: 1e-4, net_arch=[32])
        state = {"obs": torch.from_numpy(obs)}
        with torch.no_grad():
            sampled, values, old_scores = policy(state)
            replay_values, scores, entropy = policy.evaluate_actions(state, sampled.float())
            np.testing.assert_array_equal(sampled[0, :2].numpy(), [4, 2])
            cells = torch.floor(state["obs"][:, None, :3] * 30) + policy.directions[sampled].cumsum(1)
            assert ((cells >= 0) & (cells < 30)).all()
            torch.testing.assert_close(replay_values, values)
            torch.testing.assert_close(scores, old_scores)
            assert torch.isfinite(entropy).all()
        # Each peer sees the actual turn, including the just-reached point, in distance order.
        for observer in (1, 2):
            plans = obs[observer, 98:338].reshape(3, 20, 4)
            expected = obs[0, :3] - obs[observer, :3]
            peer = next(plan for plan in plans if np.allclose(plan[0, :3], expected, atol=1e-6))
            np.testing.assert_array_equal(peer[:, 3], [0.5, 1, 1] + [-1] * 17)
            np.testing.assert_allclose(np.diff(peer[:, :3], axis=0) * 30,
                                       [[0, 0, 1], [0, 1, 0]] + [[1, 0, 0]] * 17, atol=1e-5)
        # Contradict the two locked actions. Godot must preserve them and commit a new third.
        action[0, :3] = [1, 1, 5]
        moved, _, _, _ = env.step(action)
        obs = moved["obs"]
        np.testing.assert_allclose((obs[0, :3] - start[0, :3]) * 30, [1, 0, 1], atol=1e-5)
        np.testing.assert_array_equal(obs[0, -80:-72], [0, 1, 0, 1, 0, 0, -1, 1])
        moved, _, _, _ = env.step(action)
        np.testing.assert_allclose((moved["obs"][0, :3] - start[0, :3]) * 30, [1, 1, 1], atol=1e-5)
        reset, _, done, infos = env.step(action)
        assert done.all() and not reset["obs"][:, -80:].any()
        assert infos[0]["started_moves"] == 4 and infos[0]["busy_actions"] == 0


def check_local_step(args):
    local = copy(args)
    local.mission = "patrol"
    local.scenario = "open"
    local.action_mode = "local_step"
    local.action_repeat = 4
    local.max_episode_timesteps = 3
    local.patrol_drone_gain_reward_weight = 0.0  # Isolate penalty differences between drones.
    script = ("--script", "res://training/tests/short_episode.gd")
    with open_environment(local, script + ("--local-step-fixture",)) as env:
        obs = env.reset()["obs"]
        assert obs.shape == (3, 114) and env.action_space.shape == (3,)
        assert obs[0, 0] < 1 / 30 and obs[0, -7] == 0
        np.testing.assert_array_equal(obs[0, -3:], [0, 0, -1])
        hold = np.zeros((3, 3), dtype=np.float32)
        action = hold.copy()
        action[0, 0] = -1
        after_block, rewards, dones, _ = env.step(action)
        assert not dones.any() and rewards[1] > 0.0
        np.testing.assert_array_equal(after_block["obs"][:, :3], obs[:, :3])
        np.testing.assert_allclose(rewards[1] - rewards[0], 0.05, atol=1e-6)
        action[0, 0] = 1
        after_move, _, dones, _ = env.step(action)
        assert not dones.any() and after_move["obs"][0, -7] == 0
        np.testing.assert_allclose(after_move["obs"][0, 0] - obs[0, 0], 2 / 30, atol=1e-6)
        np.testing.assert_array_equal(after_move["obs"][0, -3:], [1, 0, 0])
        _, _, dones, infos = env.step(hold)
        assert dones.all() and infos[0]["TimeLimit.truncated"]
        assert infos[0]["busy_action_pct"] == 0 and infos[0]["started_move_pct"] > 0
        assert infos[0]["static_rejections"] == infos[0]["rejected_moves"] == 1
        assert infos[0]["hold_action_pct"] > 0 and infos[1]["hold_action_pct"] == 100

    local.max_episode_timesteps = 10
    with open_environment(local, script + ("--shared-failure-fixture",)) as env:
        env.reset()
        for _ in range(local.max_episode_timesteps):
            _, rewards, dones, infos = env.step(hold)
            if dones.all():
                assert all(info["battery_depleted"] and not info["TimeLimit.truncated"] for info in infos)
                assert all(info["terminal_observation"]["obs"][7] > 0.9 for info in infos[1:])
                assert rewards[0] < -1 and np.all(rewards[1:] > -1)
                break
        else:
            raise AssertionError("Expected a shared failure after one drone exhausted its battery")


def check_discrete_step(args):
    discrete = copy(args)
    discrete.mission = "patrol"
    discrete.scenario = "open"
    discrete.action_mode = "discrete"
    discrete.action_repeat = 4
    discrete.max_episode_timesteps = 3
    discrete.patrol_drone_gain_reward_weight = 0.0
    script = ("--script", "res://training/tests/short_episode.gd", "--local-step-fixture")
    with open_environment(discrete, script) as env:
        assert isinstance(env.action_space, spaces.MultiDiscrete)
        np.testing.assert_array_equal(env.action_space.nvec, [7])
        obs = env.reset()["obs"]
        assert obs.shape == (3, 114)
        np.testing.assert_array_equal(obs[0, 77:79], [1, -1])
        hold = np.full((3, 1), 6, dtype=np.int64)
        action = hold.copy()
        action[0, 0] = 1  # -X is out of bounds.
        rejected, rewards, dones, _ = env.step(action)
        assert not dones.any() and rewards[0] < rewards[1]
        np.testing.assert_array_equal(rejected["obs"][:, :3], obs[:, :3])
        action[0, 0] = 0
        moved, _, dones, _ = env.step(action)
        assert not dones.any() and moved["obs"][0, -7] == 0
        np.testing.assert_allclose(moved["obs"][0, 0] - obs[0, 0], 3 / 30, atol=1e-6)
        _, _, dones, infos = env.step(hold)
        assert dones.all() and infos[0]["TimeLimit.truncated"]
        assert infos[0]["static_rejections"] == 1 and infos[0]["started_move_pct"] > 0
        assert infos[1]["hold_action_pct"] == 100


def check_bounded_routes(args):
    route = copy(args)
    route.mission = "patrol"
    route.scenario = "open"
    route.action_mode = "bounded_routes"
    route.action_repeat = 8
    route.mpc_prediction_horizon = 20
    route.mpc_execution_steps = 3
    route.max_episode_timesteps = 2
    script = ("--script", "res://training/tests/short_episode.gd", "--local-step-fixture")
    with open_environment(route, script) as env:
        np.testing.assert_array_equal(env.action_space.nvec, [19])
        start = env.reset()["obs"]
        assert start.shape == (3, 342) and start[0, 0] < 1 / 30
        hold = np.full((3, 1), 6, dtype=np.int64)
        turn = hold.copy()
        turn[0, 0] = 1  # -X reflects inward from this boundary spawn.
        moved, _, dones, _ = env.step(turn)
        assert not dones.any() and moved["obs"][0, 0] > start[0, 0]
        assert moved["obs"][0, 0] - start[0, 0] <= 6 / 30 + 1e-6
        _, _, dones, infos = env.step(hold)
        assert dones.all() and infos[0]["busy_actions"] == 0
        assert infos[0]["started_moves"] == 1 and infos[0]["rejected_moves"] == 0


def check_adjacent26(args):
    adjacent = copy(args)
    adjacent.mission = "patrol"
    adjacent.scenario = "open"
    adjacent.action_mode = "adjacent26"
    adjacent.action_repeat = 1
    adjacent.max_episode_timesteps = 4
    script = ("--script", "res://training/tests/short_episode.gd", "--local-step-fixture")
    with open_environment(adjacent, script) as env:
        np.testing.assert_array_equal(env.action_space.nvec, [27])
        start = env.reset()["obs"]
        assert start.shape == (3, 141) and np.isfinite(start).all()
        assert start[0, -27] == 1 and start[0, -26] == 0 and start[0, -21] == 1
        hold = np.full((3, 1), 6, dtype=np.int64)
        action = hold.copy()
        action[0, 0] = 1  # Outside the grid.
        rejected, _, dones, _ = env.step(action)
        assert not dones.any()
        np.testing.assert_allclose(rejected["obs"][0, :3], start[0, :3], atol=1e-6)
        action[0, 0] = 0  # One voxel along +X.
        moved, _, dones, _ = env.step(action)
        assert not dones.any()
        np.testing.assert_allclose(moved["obs"][0, :3] - start[0, :3], [1 / 30, 0, 0], atol=1e-6)
        for _ in range(3):
            _, _, dones, infos = env.step(hold)
            if dones.all():
                break
        assert dones.all() and infos[0]["static_rejections"] == 1
        assert infos[0]["started_moves"] == 1 and infos[1]["hold_actions"] > 0


def check_collision_reset(args):
    collision = copy(args)
    collision.action_mode = "adjacent26"
    collision.scenario = "open"
    collision.mission = "patrol"
    collision.max_episode_timesteps = 20
    script = ("--script", "res://training/tests/short_episode.gd", "--local-step-fixture", "--collision-fixture")
    with open_environment(collision, script) as env:
        env.reset()
        terminals = 0
        for _ in range(12):
            obs, _, dones, infos = env.step(np.full((3, 1), 6, dtype=np.int64))
            if dones.any():
                assert dones.all()
                assert all("Teammate Collision" in info["termination_reason"] for info in infos)
                assert infos[0]["hit_teammate"] and infos[1]["hit_teammate"]
                assert not infos[0]["TimeLimit.truncated"]
                assert not np.array_equal(obs["obs"][0, :3], obs["obs"][1, :3])
                terminals += 1
                if terminals == 2:
                    return
        raise AssertionError("Expected two collision terminals and automatic resets")


def check_bumper_success(args):
    trial = copy(args)
    trial.action_mode = "adjacent26"
    trial.adjacent_safety = "enforce"
    trial.macro_actions = True
    trial.scenario = "open"
    trial.mission = "coverage"
    trial.sensor_shape = "legacy"
    trial.max_episode_timesteps = 20
    script = ("--script", "res://training/tests/short_episode.gd", "--bumper-success-fixture")
    with open_environment(trial, script) as env:
        env.reset()
        obs, rewards, dones, infos = env.step(np.full((3, 1), 6, dtype=np.int64))
        assert dones.all(), "bumper collision did not reach the terminal transition"
        assert all(not info["is_success"] and info["hit_teammate"] for info in infos)
        assert all("Teammate Collision" in info["termination_reason"] for info in infos)
        assert infos[0]["collision_event"]["source"] in ("bumper-body", "bumper-area")
        assert rewards[0] < 0 and rewards[1] < 0 and rewards[2] > rewards[0]
        assert infos[0]["collision_event"]["physics_frame"] > 0
        assert set(infos[0]["collision_event"]["pair_ids"]) == {0, 1}
        assert all(info["terminal_observation"]["obs"].shape == (141,) for info in infos)
        assert not np.array_equal(obs["obs"][0, :3], obs["obs"][1, :3])
        saved_event = dict(infos[0]["collision_event"])
        _, _, next_dones, next_infos = env.step(np.full((3, 1), 6, dtype=np.int64))
        assert not next_dones.any(), "collision leaked into the next reset episode"
        assert infos[0]["collision_event"] == saved_event
        assert all(not info.get("hit_teammate", False) for info in next_infos)


def check_reserve_abort(args):
    trial = copy(args)
    trial.action_mode = "adjacent26"
    trial.scenario = "open"
    trial.mission = "coverage"
    trial.max_episode_timesteps = 20
    trial.battery_seconds = 0.2
    trial.battery_reserve_abort_threshold = 0.9
    with open_environment(trial) as env:
        env.reset()
        for _ in range(20):
            _, _, dones, infos = env.step(np.full((3, 1), 6, dtype=np.int64))
            if dones.all():
                assert all(info["battery_reserve_abort"] for info in infos)
                assert all(not info["battery_depleted"] and not info["is_success"] for info in infos)
                assert "Reserve Abort" in infos[0]["termination_reason"]
                return
        raise AssertionError("Expected a reserve abort before depletion")


def check_reserve_return(args, mode="return"):
    trial = copy(args)
    trial.action_mode = "adjacent26"
    trial.adjacent_safety = "enforce"
    trial.macro_actions = True
    trial.scenario = "open"
    trial.mission = "coverage"
    trial.max_episode_timesteps = 300 if mode == "land" else 30
    trial.battery_seconds = 10
    trial.battery_reserve_abort_threshold = 0.99
    trial.battery_reserve_mode = mode
    with open_environment(trial) as env:
        assert env.venv.get_run_settings()[0]["battery_reserve_mode"] == mode
        env.reset()
        for _ in range(trial.max_episode_timesteps):
            _, _, dones, infos = env.step(np.full((3, 1), 6, dtype=np.int64))
            if dones.all():
                expected = "Recovery Landed" if mode == "land" else "Recovery Completed"
                assert infos[0]["termination_reason"] == expected, infos[0]["termination_reason"]
                assert not infos[0]["is_success"] and not infos[0]["battery_depleted"]
                return
        raise AssertionError("Expected return completion before depletion")


def check_domain_randomization(args):
    trial = copy(args)
    trial.action_mode = "adjacent26"
    trial.adjacent_safety = "enforce"
    trial.macro_actions = True
    trial.coordinated_frontiers = True
    trial.mission = "coverage"
    trial.scenario = "forest"
    trial.max_episode_timesteps = 8
    trial.battery_seconds = 1000
    trial.domain_clean_fraction = 0.0

    def run(enabled):
        trial.domain_randomization = enabled
        with open_environment(trial) as env:
            settings = env.venv.get_run_settings()[0]
            assert settings["domain_randomization"] is enabled
            obs = env.reset()["obs"]
            assert np.isfinite(obs).all()
            assert np.isin(obs[:, -27:], [0.0, 1.0]).all()
            initial = obs.copy()
            for _ in range(8):
                actions = np.full((env.num_envs, 1), 6, dtype=np.int64)
                obs, rewards, dones, infos = env.step(actions)
                assert np.isfinite(obs["obs"]).all() and np.isfinite(rewards).all()
            assert dones.all()
            info = infos[0]
            record = json.loads(info["domain_episode_record"]) if enabled else {}
            assert bool(record) is enabled
            assert 0.0 <= info["estimated_coverage_pct"] <= 100.0
            assert 0.0 <= info["battery_min_ratio"] <= 1.0
            return initial, record, info["layout_hash"], info["start_state_hash"]

    run(False)
    first, record, layout, starts = run(True)
    again, other_record, other_layout, other_starts = run(True)
    np.testing.assert_array_equal(first, again)
    assert record == other_record and layout == other_layout and starts == other_starts
    trial.adjacent_safety = "estimated"
    trial.max_episode_timesteps = 20
    with open_environment(trial) as env:
        assert env.venv.get_run_settings()[0]["adjacent_geometry_version"] == "adjacent_estimated_boxes_v1"
        env.reset()
        for _ in range(trial.max_episode_timesteps):
            _, _, dones, infos = env.step(np.full((3, 1), 6, dtype=np.int64))
            if dones.all():
                assert infos[0]["timed_command_deliveries"] > 0
                break
        else:
            raise AssertionError("Estimated-safety trial did not terminate")


def check_randomized_motion_commands(args):
    trial = copy(args)
    trial.action_mode = "adjacent26"
    trial.adjacent_safety = "enforce"
    trial.macro_actions = True
    trial.mission = "coverage"
    trial.scenario = "open"
    trial.domain_randomization = True
    trial.domain_clean_fraction = 0.0
    trial.max_episode_timesteps = 24
    trial.battery_seconds = 1000
    with open_environment(trial) as env:
        obs = env.reset()["obs"]
        for _ in range(trial.max_episode_timesteps):
            masks = obs[:, -27:]
            actions = np.array([
                [next((i for i in range(27) if i != 6 and mask[i] > 0.5), 6)]
                for mask in masks
            ], dtype=np.int64)
            result, rewards, dones, infos = env.step(actions)
            obs = result["obs"]
            assert np.isfinite(obs).all() and np.isfinite(rewards).all()
            if dones.all():
                assert sum(info["started_moves"] for info in infos) > 0
                assert sum(info["timed_command_ack_counts"]["queued"] for info in infos) > 0
                return
        raise AssertionError("Randomized motion command trial did not terminate")



if __name__ == "__main__":
    torch.set_num_threads(1)
    torch.manual_seed(1)
    parser = build_parser()
    args = parser.parse_args()
    if not args.godot_path or args.action_repeat != 1:
        parser.error("Provide --godot_path and use --action_repeat 1")
    first = check_episode(args)
    np.testing.assert_array_equal(first, check_episode(args))
    check_patrol_time_limit(args)
    check_motion_feedback(args)
    check_trajectory(args)
    check_local_step(args)
    check_discrete_step(args)
    check_bounded_routes(args)
    check_adjacent26(args)
    check_collision_reset(args)
    check_bumper_success(args)
    check_domain_randomization(args)
    check_randomized_motion_commands(args)
    check_reserve_abort(args)
    check_reserve_return(args)
    check_reserve_return(args, "land")
    print("Passed seeded resets, heat and motion feedback, continuous/discrete moves, rolling trajectories, bounded routes, shared failure, and time limits.")
