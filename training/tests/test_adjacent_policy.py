import unittest

import numpy as np
import torch as th
from gymnasium import spaces

from adjacent_policy import AdjacentPolicy


class AdjacentPolicyTest(unittest.TestCase):
    def test_mask_is_used_for_sampling_and_ppo_scoring(self):
        observation_space = spaces.Dict({"obs": spaces.Box(-1, 1, (138,), dtype=np.float32)})
        policy = AdjacentPolicy(observation_space, spaces.MultiDiscrete([27]),
                                lambda _: 0.001, net_arch=[16])
        obs = {"obs": th.zeros(8, 138)}
        obs["obs"][:, -27 + 6] = 1  # Hold is always available.
        obs["obs"][:4, -27] = 1
        for deterministic in (False, True):
            actions, values, old_log_prob = policy(obs, deterministic=deterministic)
            self.assertTrue(th.all((actions == 6) | ((actions == 0) & (th.arange(8)[:, None] < 4))))
            new_values, log_prob, entropy = policy.evaluate_actions(obs, actions)
            th.testing.assert_close(values, new_values)
            th.testing.assert_close(old_log_prob, log_prob)
            th.testing.assert_close(entropy[4:], th.zeros(4))
            distribution = policy.get_distribution(obs)
            self.assertTrue(th.all(distribution.distribution[0].probs[4:, 6] == 1))
