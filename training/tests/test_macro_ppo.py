import unittest
from unittest.mock import patch

import gymnasium as gym
import numpy as np
from stable_baselines3.common.vec_env import DummyVecEnv

from macro_ppo import Decision, MacroPPO, episode_advantages


class TestDrone(gym.Env):
    observation_space = gym.spaces.Dict({"obs": gym.spaces.Box(-1, 1, shape=(1,), dtype=np.float32)})
    action_space = gym.spaces.MultiDiscrete([7])

    def __init__(self, ready_ticks):
        self.ready_ticks = ready_ticks

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.tick = 0
        return {"obs": np.zeros(1, dtype=np.float32)}, {}

    def step(self, action):
        self.tick += 1
        done = self.tick == 4
        info = {"decision_ready": self.tick in self.ready_ticks or done}
        return {"obs": np.zeros(1, dtype=np.float32)}, 1.0, False, done, info


class MacroPPOTest(unittest.TestCase):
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


if __name__ == "__main__":
    unittest.main()
