import unittest
from unittest.mock import patch

import gymnasium as gym
import numpy as np
import torch
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import DummyVecEnv

from macro_ppo import Decision, MacroPPO, episode_advantages
from train_sb3 import ProjectGodotEnv


class TestDrone(gym.Env):
    observation_space = gym.spaces.Dict({"obs": gym.spaces.Box(-1, 1, shape=(1,), dtype=np.float32)})
    action_space = gym.spaces.MultiDiscrete([7])

    def __init__(self, ready_ticks, *, length=4, timeout=True):
        self.ready_ticks = ready_ticks
        self.length = length
        self.timeout = timeout

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.tick = 0
        return {"obs": np.zeros(1, dtype=np.float32)}, {}

    def step(self, action):
        self.tick += 1
        done = self.tick == self.length
        info = {"decision_ready": self.tick in self.ready_ticks or done}
        state = np.array([self.tick / self.length], dtype=np.float32)
        return {"obs": state}, 1.0, done and not self.timeout, done and self.timeout, info


class Rollouts(BaseCallback):
    def __init__(self):
        super().__init__()
        self.buffers = []

    def _on_step(self):
        return True

    def _on_rollout_end(self):
        self.buffers.append(self.model.rollout_buffer)


class MacroPPOTest(unittest.TestCase):
    def test_parallel_launcher_serializes_boolean_options(self):
        env = object.__new__(ProjectGodotEnv)
        with patch("train_sb3.subprocess.Popen") as launch:
            env._launch_env("godot.exe", 12345, False, None, 2, 1, 4,
                            graph_observations=True, other=False)
        command = launch.call_args.args[0]
        self.assertIn("--graph_observations=true", command)
        self.assertIn("--other=false", command)

    def test_independent_world_resets(self):
        env = DummyVecEnv([lambda: TestDrone({1, 2}, length=2, timeout=False),
                           lambda: TestDrone({1, 2, 3}, length=3, timeout=True)])
        self.addCleanup(env.close)
        model = MacroPPO("MultiInputPolicy", env, n_steps=4, batch_size=4, n_epochs=1,
                         gamma=0.5, device="cpu")
        records = Rollouts()
        model.learn(16, callback=records)
        self.assertGreaterEqual(model.num_timesteps, 16)
        self.assertTrue(all(np.isfinite(b.advantages).all() for b in records.buffers))
        self.assertTrue(any(np.sum(b.episode_starts) > 2 for b in records.buffers))

    def setUp(self):
        self.addCleanup(torch.set_num_threads, torch.get_num_threads())
        torch.set_num_threads(1)

    def test_discount_and_gae_use_elapsed_ticks(self):
        first = Decision({}, np.zeros(1), 1.0, 0.0)
        second = Decision({}, np.zeros(1), 3.0, 0.0)
        for r in (2, 4):
            first.tick(r, gamma=0.5)
        second.tick(10, gamma=0.5)
        self.assertEqual((first.reward, first.ticks, first.discount), (4.0, 2, 0.25))
        np.testing.assert_allclose(episode_advantages([first, second], 0.5), [4.1875, 7.0])
        np.testing.assert_allclose(episode_advantages([first, second], 1.0) + [1, 3], [6.5, 10.0])

    def test_forced_wait_keeps_sample_and_log_probability(self):
        env = DummyVecEnv([lambda: TestDrone({1, 2, 3}, length=3)])
        self.addCleanup(env.close)
        model = MacroPPO("MultiInputPolicy", env, n_steps=3, batch_size=3, n_epochs=1, device="cpu")
        sampled = torch.tensor([[2]])
        values = torch.tensor([[0.5]])
        log_probs = torch.tensor([-0.7])
        model._last_obs = env.reset()
        model._last_episode_starts = np.ones(1, dtype=bool)
        pending = [None]
        with patch.object(model.policy, "forward", return_value=(sampled, values, log_probs)):
            wire = model._choose_actions(np.ones(1, dtype=bool), pending)
        pending[0].tick(1.0, 0.9)
        self.assertEqual(int(wire[0, 0]), 2)
        self.assertEqual(int(pending[0].action[0]), 2)
        self.assertAlmostEqual(pending[0].log_prob, -0.7, places=5)

    def test_policy_is_called_only_for_ready_drones(self):
        env = DummyVecEnv([lambda: TestDrone({3}), lambda: TestDrone({1, 2, 3})])
        self.addCleanup(env.close)
        policy = MacroPPO("MultiInputPolicy", env, n_steps=3, batch_size=3, n_epochs=1, gamma=0.5, device="cpu")
        with patch.object(policy.policy, "forward", wraps=policy.policy.forward) as forward:
            policy.learn(6)
        counts = [call.args[0]["obs"].shape[0] for call in forward.call_args_list]
        self.assertEqual(counts, [2, 1, 1, 2])
        self.assertEqual(policy.num_timesteps, 6)
        self.assertEqual(policy._n_updates, 1)
        np.testing.assert_allclose(policy.rollout_buffer.rewards.ravel(), [1.75, 1, 1, 1, 1, 1])

    def test_rollout_cut_waits_for_pending_actions_and_bootstraps_without_reset(self):
        env = DummyVecEnv([lambda: TestDrone({3, 5}, length=6), lambda: TestDrone(range(1, 7), length=6)])
        self.addCleanup(env.close)
        model = MacroPPO("MultiInputPolicy", env, n_steps=2, batch_size=2, n_epochs=1,
                         gamma=0.5, gae_lambda=1, device="cpu")
        records = Rollouts()
        with patch.object(model.policy, "predict_values", side_effect=lambda obs: obs["obs"] * 8):
            model.learn(7, callback=records)
        # Target 4 is reached at tick 3. By tick 5 both drones are ready again.
        self.assertEqual([b.buffer_size for b in records.buffers], [4, 3])
        first, second = records.buffers
        np.testing.assert_allclose(first.returns.ravel(), [1.75 + 0.125 * 4, 2.25, 2.5, 3])
        np.testing.assert_array_equal(first.episode_starts.ravel(), [1, 1, 0, 0])
        np.testing.assert_array_equal(second.episode_starts.ravel(), [0, 0, 0])
        np.testing.assert_allclose(second.observations["obs"].ravel(), [0.5, 0.5, 4 / 6])
        self.assertEqual(env.envs[0].tick, 5)
        self.assertEqual(model.num_timesteps, 7)
        self.assertTrue(all(len(batch.actions) > 1 for batch in second.get(2)))

    def test_collection_finishes_slow_move_without_global_barrier(self):
        env = DummyVecEnv([lambda: TestDrone({5}, length=6), lambda: TestDrone(range(1, 7), length=6)])
        self.addCleanup(env.close)
        model = MacroPPO("MultiInputPolicy", env, n_steps=2, batch_size=2, n_epochs=1, gamma=0.5, device="cpu")
        # Four fast moves reach the target while the other drone is still in flight.
        model.learn(4)
        self.assertEqual(model.num_timesteps, 5)
        self.assertEqual(env.envs[0].tick, 5)
        np.testing.assert_allclose(model.rollout_buffer.rewards.ravel(), [1, 1, 1, 1, 1.9375])

    def test_streams_that_never_align_still_update(self):
        class AlternatingDrone(TestDrone):
            def __init__(self, phase):
                super().__init__(set(), length=10000)
                self.phase = phase

            def step(self, action):
                obs, reward, terminated, truncated, info = super().step(action)
                info["decision_ready"] = (self.tick + self.phase) % 2 == 0
                return obs, reward, terminated, truncated, info

        env = DummyVecEnv([lambda: AlternatingDrone(0), lambda: AlternatingDrone(1)])
        self.addCleanup(env.close)
        model = MacroPPO("MultiInputPolicy", env, n_steps=4, batch_size=4, n_epochs=1, device="cpu")
        records = Rollouts()
        model.learn(24, callback=records)
        self.assertGreater(model._n_updates, 1)
        self.assertGreater(len(records.buffers), 1)
        self.assertLess(env.envs[0].tick, 100)

    def test_drain_cap_discards_unfinished_action(self):
        env = DummyVecEnv([lambda: TestDrone(set(), length=100),
                           lambda: TestDrone(range(1, 100), length=100)])
        self.addCleanup(env.close)
        model = MacroPPO("MultiInputPolicy", env, n_steps=2, batch_size=2, n_epochs=1, device="cpu")
        model.MAX_DRAIN_TICKS = 3
        model.learn(4)
        self.assertEqual(model._n_updates, 1)
        self.assertLess(env.envs[0].tick, 10)
        self.assertEqual(model.rollout_buffer.buffer_size, 4)

    def test_time_limit_uses_terminal_state_only_and_does_not_cross_reset(self):
        for timeout in (True, False):
            env = DummyVecEnv([lambda: TestDrone({1}, timeout=timeout)])
            self.addCleanup(env.close)
            model = MacroPPO("MultiInputPolicy", env, n_steps=4, batch_size=2, n_epochs=1,
                             gamma=0.5, gae_lambda=1, device="cpu")
            with patch.object(model.policy, "predict_values", side_effect=lambda obs: obs["obs"] * 8):
                model.learn(4)
            last_return = 1.75 + (0.125 * 8 if timeout else 0)
            np.testing.assert_allclose(model.rollout_buffer.returns.ravel(), [1 + 0.5 * last_return, last_return] * 2)
            np.testing.assert_array_equal(model.rollout_buffer.episode_starts.ravel(), [1, 0, 1, 0])

    def test_single_rollout_uses_nonzero_scheduled_learning_rate(self):
        env = DummyVecEnv([lambda: TestDrone({1, 2, 3})])
        self.addCleanup(env.close)
        model = MacroPPO("MultiInputPolicy", env, n_steps=4, batch_size=2, n_epochs=1,
                         learning_rate=lambda progress: progress * 0.001, device="cpu")
        before = model.policy.action_net.weight.detach().clone()
        model.learn(4)
        self.assertFalse(torch.equal(before, model.policy.action_net.weight))


if __name__ == "__main__":
    unittest.main()
