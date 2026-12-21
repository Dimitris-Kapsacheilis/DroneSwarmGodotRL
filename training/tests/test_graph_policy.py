import unittest

import numpy as np
import torch
from gymnasium import spaces

from graph_policy import GraphFeaturesExtractor
from trajectory_policy import TrajectoryPolicy


class GraphPolicyTest(unittest.TestCase):
    def setUp(self):
        torch.manual_seed(3)
        self.space = spaces.Dict({"obs": spaces.Box(-1, 1, shape=(187,), dtype=np.float32)})
        self.options = dict(capacity=3, horizon=4, state_offset=50, plan_offset=95)
        self.obs = torch.rand(2, 187)
        self.obs[:, 162:165] = torch.tensor([1, 1, 0])
        self.obs[:, -22:-16] = 1
        self.obs[:, -16:] = 0

    def test_permutation_padding_and_empty_neighbors(self):
        extractor = GraphFeaturesExtractor(self.space, **self.options)
        changed = self.obs.clone()
        changed[:, 50:74] = self.obs[:, 50:74].reshape(2, 3, 8)[:, [2, 0, 1]].reshape(2, 24)
        changed[:, 95:143] = self.obs[:, 95:143].reshape(2, 3, 16)[:, [2, 0, 1]].reshape(2, 48)
        changed[:, 162:165] = self.obs[:, 162:165][:, [2, 0, 1]]
        changed[:, 50:58] = 999
        changed[:, 95:111] = 999
        torch.testing.assert_close(extractor({"obs": self.obs}), extractor({"obs": changed}))
        changed[:, 162:165] = 0
        features = extractor({"obs": changed})
        torch.testing.assert_close(features[:, -65:], torch.zeros_like(features[:, -65:]))
        features.sum().backward()
        self.assertTrue(all(p.grad is None or torch.isfinite(p.grad).all() for p in extractor.parameters()))

    def test_actor_critic_and_teacher_forcing(self):
        policy = TrajectoryPolicy(self.space, spaces.MultiDiscrete([6] * 4), lambda _: 1e-4,
            net_arch=[32], features_extractor_class=GraphFeaturesExtractor,
            features_extractor_kwargs=self.options)
        actions, values, scores = policy({"obs": self.obs}, deterministic=True)
        replay_values, replay_scores, entropy = policy.evaluate_actions({"obs": self.obs}, actions)
        torch.testing.assert_close(values, replay_values)
        torch.testing.assert_close(scores, replay_scores)
        (replay_values.mean() + replay_scores.mean() + entropy.mean()).backward()
        self.assertTrue(all(p.grad is None or torch.isfinite(p.grad).all() for p in policy.parameters()))
