import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import torch
from gymnasium import spaces
from stable_baselines3.common.vec_env import VecNormalize
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
import gymnasium as gym

from diagnostics import TrainingDiagnostics
from train_sb3 import validate_trajectory_checkpoint, validate_trajectory_space
from trajectory_policy import TrajectoryPolicy
from checkpoints import save_model_atomically


class TrajectoryPolicyTest(unittest.TestCase):
    def setUp(self):
        old_threads = torch.get_num_threads()
        self.addCleanup(torch.set_num_threads, old_threads)
        torch.set_num_threads(1)
        torch.manual_seed(77)
        self.policy = TrajectoryPolicy(
            spaces.Dict({"obs": spaces.Box(-1, 1, shape=(440,), dtype=np.float32)}),
            spaces.MultiDiscrete([6] * 20), lambda _: 1e-4, net_arch=[32],
        )
        self.obs = {"obs": torch.zeros(4, 440)}
        self.obs["obs"][:, -86:-80] = 1
        self.obs["obs"][1:, -80:-72] = torch.tensor([1, 0, 0, 1, 0, 0, -1, 1])

    def test_rollout_matches_batched_teacher_forcing(self):
        for deterministic in (False, True):
            with torch.no_grad():
                sampled, values, scores = self.policy(self.obs, deterministic=deterministic)
            self.assertTrue((sampled[1:, :2] == torch.tensor([0, 5])).all())
            # Replay must condition on the actual locked tokens even if padding was modified.
            sampled[1:, :2] = 1
            replay_values, replay_scores, entropy = self.policy.evaluate_actions(self.obs, sampled.float())
            torch.testing.assert_close(replay_values, values)
            torch.testing.assert_close(replay_scores, scores)
            self.assertTrue(torch.isfinite(entropy).all())
            self.policy.zero_grad()
            replay_scores.mean().backward()
            self.assertGreater(self.policy.decoder.weight_hh_l0.grad.norm().item(), 0)

    def test_short_horizon_checkpoint_replay(self):
        class ShortEnv(gym.Env):
            observation_space = spaces.Dict({"obs": spaces.Box(-1, 1, shape=(184,), dtype=np.float32)})
            action_space = spaces.MultiDiscrete([6] * 4)

            def reset(self, *, seed=None, options=None):
                return {"obs": np.zeros(184, dtype=np.float32)}, {}

        env = DummyVecEnv([ShortEnv])
        self.addCleanup(env.close)
        model = PPO(TrajectoryPolicy, env, n_steps=2, batch_size=2, device="cpu",
                    policy_kwargs={"net_arch": [32]})
        obs = env.reset()
        obs["obs"][:, -22:-16] = 1
        obs["obs"][:, -16:-12] = [1, 0, 0, 1]
        with torch.no_grad():
            action, value, _ = model.policy({k: torch.from_numpy(v) for k, v in obs.items()}, deterministic=True)
        with tempfile.TemporaryDirectory() as temp:
            path = save_model_atomically(model, Path(temp) / "model.zip")
            loaded = PPO.load(path, device="cpu")
            with torch.no_grad():
                actual, actual_value, _ = loaded.policy(
                    {k: torch.from_numpy(v) for k, v in obs.items()}, deterministic=True)
            torch.testing.assert_close(actual, action)
            torch.testing.assert_close(actual_value, value, rtol=1e-5, atol=1e-6)

    def test_locked_prefix_has_zero_log_probability_cost(self):
        with torch.no_grad():
            self.policy.action_net.weight.zero_()
            actions, _, scores = self.policy(self.obs)
            _, replay_scores, entropy = self.policy.evaluate_actions(self.obs, actions)
        expected = -math.log(6) * torch.tensor([20., 18., 18., 18.])
        torch.testing.assert_close(scores, expected)
        torch.testing.assert_close(replay_scores, expected)
        torch.testing.assert_close(entropy, torch.full_like(entropy, math.log(6)))

    def test_steps_stay_in_bounds_at_a_corner(self):
        self.obs["obs"][:, -86:-80] = torch.tensor([2, 0, 2, 0, 0, 2]) / 20
        with torch.no_grad():
            actions, _, scores = self.policy(self.obs)
            positions = self.policy.directions[actions].cumsum(1) + torch.tensor([0, 0, 2])
            self.assertTrue(((positions >= 0) & (positions <= 2)).all())
            _, replay_scores, _ = self.policy.evaluate_actions(self.obs, actions)
            torch.testing.assert_close(scores, replay_scores)

    def test_decoding_json_doubles_matches_float_observations(self):
        state = self.obs["obs"].numpy()
        expected, _ = self.policy.predict({"obs": state}, deterministic=True)
        actual, _ = self.policy.predict({"obs": state.astype(np.float64)}, deterministic=True)
        np.testing.assert_array_equal(actual, expected)

    def test_incompatible_simulator_and_normalization_are_rejected(self):
        world = dict(action_mode="trajectory", trajectory_encoding="adjacent_gru_v1",
                     trajectory_waypoints=20, trajectory_execution_waypoints=3)
        validate_trajectory_space(self.policy.action_space, [world], {"mpc_execution_steps": 3})
        for options in ({"mpc_prediction_horizon": 6}, {"mpc_execution_steps": 1}):
            with self.assertRaises(RuntimeError):
                validate_trajectory_space(self.policy.action_space, [world], options)
        with self.assertRaises(RuntimeError):
            validate_trajectory_space(spaces.MultiDiscrete([7]), [world], {})
        env = Mock(spec=VecNormalize, norm_obs=True)
        with self.assertRaisesRegex(ValueError, "raw boundary"):
            validate_trajectory_checkpoint(Mock(policy=self.policy), env)

    def test_action_statistics_exclude_locked_prefix_and_count_shared_failures(self):
        world = dict(action_mode="trajectory", trajectory_execution_waypoints=3)
        callback = TrainingDiagnostics(None, [world], 0, [])
        callback.model = Mock(action_space=self.policy.action_space)
        callback.model.ep_info_buffer = [
            dict(hit_nfz=i == 0, termination_reason="NFZ Violation (Drone_0)", coverage_pct=25.0) for i in range(3)
        ]
        buffer = callback.model.rollout_buffer
        buffer.observations = {"obs": self.obs["obs"][1:].numpy()[:, None, :]}
        buffer.actions = np.array([[[0, 5, 2] + [4] * 17]] * 3)
        callback.on_rollout_end()
        stats = {call.args[0]: call.args[1] for call in callback.model.logger.record.call_args_list}
        self.assertEqual(stats["rollout/nfz_violation_pct"], 100)
        self.assertEqual(stats["actions/commit_2_pct"], 100)
        self.assertEqual(stats["actions/discrete_0_pct"], 0)
        self.assertAlmostEqual(stats["actions/discrete_4_pct"], 100 * 17 / 18)

    def test_constant_logit_offset_does_not_change_ppo_ratio_or_entropy(self):
        with torch.no_grad():
            self.policy.action_net.weight.zero_()
            self.policy.action_net.bias.fill_(10000)
            actions, _, old = self.policy(self.obs)
            _, new, entropy = self.policy.evaluate_actions(self.obs, actions.float())
            torch.testing.assert_close((new - old).exp(), torch.ones_like(old))
            torch.testing.assert_close(entropy, torch.full_like(entropy, math.log(6)))

    def test_only_one_choice_after_commitment(self):
        # A two-cell corridor allows only alternation. The first fixed step
        # must move the boundary mask before the free step is decoded.
        self.obs["obs"][:, -86:-80] = torch.tensor([1, 0, 0, 0, 0, 0]) / 20
        self.obs["obs"][:, -80:-72] = torch.tensor([1, 0, 0, 1, 0, 0, 0, 0])
        actions, _, scores = self.policy(self.obs)
        torch.testing.assert_close(actions, torch.tensor([[0, 1] * 10] * 4))
        _, replay, entropy = self.policy.evaluate_actions(self.obs, actions)
        for result in (scores, replay, entropy):
            torch.testing.assert_close(result, torch.zeros_like(result))
        (replay + entropy).sum().backward()
        torch.testing.assert_close(self.policy.action_net.weight.grad, torch.zeros_like(self.policy.action_net.weight))
