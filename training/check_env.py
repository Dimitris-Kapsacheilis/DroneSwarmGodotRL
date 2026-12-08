from copy import copy

import numpy as np
from gymnasium import spaces

from evaluate import hold_action
from train_sb3 import METRIC_NAMES, build_parser, open_environment


def check_episode(args):
    with open_environment(args, ("--script", "res://training/tests/short_episode.gd")) as env:
        start = env.reset()["obs"]
        second_reset = env.reset()["obs"]
        assert env.num_envs == 3
        assert start.shape == (3, 275) and np.isfinite(start).all()
        assert env.action_space.shape == (60,)
        assert not np.array_equal(start[:, :3], second_reset[:, :3])

        terminals = 0
        for _ in range(32):
            hold = hold_action(second_reset[:, :3], np.array([30, 30, 30]), env.action_space.shape[0])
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
                assert terminal.shape == (275,) and terminal[7] == 0.0
            second_reset = obs["obs"]
            terminals += 1
            if terminals == 2:
                return start
        raise AssertionError("Expected two complete episodes without a manual reset")


def check_patrol_time_limit(args):
    patrol = copy(args)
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
        assert env.action_space.shape == (3,) and obs["obs"].shape == (3, 104)
        hold = hold_action(obs["obs"][:, :3], np.array([30, 30, 30]), env.action_space.shape[0])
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
            route = cells[0] + np.arange(5)[:, None] * direction
            if (route < 0).any() or (route >= grid).any():
                continue
            if np.linalg.norm(route[:, None] - cells[1:], axis=-1).min() > 5.0:
                candidate = route[-1]
                break
        assert candidate is not None, "The motion fixture needs a clear four-cell segment"
        action = hold_action(obs[:, :3], grid, 3)
        action[0] = 2 * candidate / (grid - 1) - 1
        next_obs, _, _, _ = env.step(action)
        assert not np.array_equal(obs[0, :3], next_obs["obs"][0, :3])
        assert np.dot(next_obs["obs"][0, 3:6], candidate - cells[0]) > 0.0
        for _ in range(motion.max_episode_timesteps - 1):
            action = hold_action(next_obs["obs"][:, :3], grid, 3)
            next_obs, _, dones, infos = env.step(action)
        assert dones.all() and infos[0]["busy_action_pct"] > 0.0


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
        assert obs.shape == (3, 111) and env.action_space.shape == (3,)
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
                assert np.all(rewards < 0)
                np.testing.assert_allclose(rewards, rewards[0], atol=1e-6)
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
        assert obs.shape == (3, 111)
        np.testing.assert_array_equal(obs[0, 74:76], [1, -1])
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
        assert start.shape == (3, 339) and start[0, 0] < 1 / 30
        hold = np.full((3, 1), 6, dtype=np.int64)
        turn = hold.copy()
        turn[0, 0] = 1  # -X reflects inward from this boundary spawn.
        moved, _, dones, _ = env.step(turn)
        assert not dones.any() and moved["obs"][0, 0] > start[0, 0]
        assert moved["obs"][0, 0] - start[0, 0] <= 6 / 30 + 1e-6
        _, _, dones, infos = env.step(hold)
        assert dones.all() and infos[0]["busy_actions"] == 0
        assert infos[0]["started_moves"] == 1 and infos[0]["rejected_moves"] == 0


if __name__ == "__main__":
    parser = build_parser()
    args = parser.parse_args()
    if not args.godot_path or args.action_repeat != 1:
        parser.error("Provide --godot_path and use --action_repeat 1")
    first = check_episode(args)
    np.testing.assert_array_equal(first, check_episode(args))
    check_patrol_time_limit(args)
    check_motion_feedback(args)
    check_local_step(args)
    check_discrete_step(args)
    check_bounded_routes(args)
    print("Passed seeded resets, heat and motion feedback, continuous/discrete moves, bounded routes, shared failure, and time limits.")
