import unittest
from unittest.mock import patch

import gymnasium as gym
import numpy as np
import torch
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import DummyVecEnv

from macro_ppo import Decision, MacroPPO, episode_advantages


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

    def test_collection_does_not_cut_a_slow_move_at_the_decision_target(self):
        env = DummyVecEnv([lambda: TestDrone({5}, length=6), lambda: TestDrone(range(1, 7), length=6)])
        self.addCleanup(env.close)
        model = MacroPPO("MultiInputPolicy", env, n_steps=2, batch_size=2, n_epochs=1, gamma=0.5, device="cpu")
        # Four fast moves reach the target while the other drone is still in flight.
        model.learn(4)
        self.assertEqual(model.num_timesteps, 6)
        self.assertEqual(env.envs[0].tick, 5)
        np.testing.assert_allclose(model.rollout_buffer.rewards.ravel(), [1.9375, 1, 1, 1, 1, 1])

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
