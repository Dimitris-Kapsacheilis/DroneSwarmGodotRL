import argparse
import unittest
from unittest.mock import Mock, patch

import numpy as np
from gymnasium.spaces import MultiDiscrete

from evaluate import apply_recorded_options, heuristic_trajectory, predict_actions
import evaluate
from patrol_eval import ScriptedSweep, fixed_window_scores, patrol_report
from train_sb3 import ENV_OPTIONS


class EvaluateTest(unittest.TestCase):
    def test_worker_assigns_port_and_reuses_checkpoint(self):
        evaluate.worker_port = 49280
        evaluate.worker_models = {}
        model = Mock(num_timesteps=123)
        trial = argparse.Namespace(port=11008, seed=10)
        with patch.object(evaluate.PPO, "load", return_value=model) as load, \
             patch.object(evaluate, "evaluate_scenario", return_value={"episodes": [{}]}) as run:
            for _ in range(2):
                result = evaluate.evaluate_forest_job((trial, [("ppo", "model.zip")]))
                self.assertEqual(result[0]["episodes"][0]["checkpoint_decisions"], 123)
            load.assert_called_once_with("model.zip", device="cpu")
            self.assertEqual(trial.port, 49280)
            self.assertEqual(run.call_count, 2)

    def test_heuristic_retains_prefix_and_uses_neighbor_interest(self):
        obs = np.zeros((1, 184), dtype=np.float32)
        obs[:, -22:-16] = [1/4, 3/4, 3/4, 3/4, 3/4, 3/4]
        obs[:, -16:-12] = [1, 0, 0, 1]
        obs[:, -34:-22].reshape(1, 6, 2)[:, 2] = [1, 1]
        actions = heuristic_trajectory(obs, 4, np.random.default_rng(1))
        self.assertEqual(actions[0, :2].tolist(), [0, 2])

    def test_record_restores_effective_settings_and_preserves_overrides(self):
        args = argparse.Namespace(**dict.fromkeys((*ENV_OPTIONS, "speedup", "action_repeat", "macro_actions")))
        args.scenario = "cluttered"
        args.nfz_training = "penalize"
        apply_recorded_options(args, {
            "mission": "patrol", "action_mode": "bounded_routes", "macro_actions": True,
            "scenario": "standard", "nfz_training": "block", "simulation_speed": 4,
            "trajectory_waypoints": 20, "trajectory_execution_waypoints": 1,
        })
        self.assertEqual(args.action_mode, "bounded_routes")
        self.assertTrue(args.macro_actions)
        self.assertEqual(args.mpc_prediction_horizon, 20)
        self.assertEqual(args.mpc_execution_steps, 1)
        self.assertEqual(args.speedup, 4)
        self.assertEqual(args.scenario, "cluttered")
        self.assertEqual(args.nfz_training, "penalize")
        self.assertEqual(args.patrol_heat_reward_weight, 100.0)
        self.assertEqual(args.patrol_team_gain_reward_weight, 0.0)
        self.assertEqual(args.patrol_drone_gain_reward_weight, 0.0)
        self.assertEqual(args.patrol_revisit_reward_weight, 0.0)

    def test_macro_inference_does_not_sample_busy_drones(self):
        model = Mock()
        model.predict.return_value = (np.array([[3], [8]]), None)
        states = {"obs": np.array([[1.0], [2.0], [3.0]])}
        ready = np.array([True, False, True])
        actions = predict_actions(model, states, ready, MultiDiscrete([19]), deterministic=False)
        np.testing.assert_array_equal(actions, [[3], [0], [8]])
        np.testing.assert_array_equal(model.predict.call_args.args[0]["obs"], [[1.0], [3.0]])
        self.assertFalse(model.predict.call_args.kwargs["deterministic"])
        predict_actions(model, states, ~np.ones(3, dtype=bool), MultiDiscrete([19]), deterministic=True)
        model.predict.assert_called_once()

    def test_sweep_uses_safe_axes_and_does_not_command_busy_drones(self):
        sweep = ScriptedSweep(dict(grid_size=[30, 30, 30], directional_obs_offset=3, action_mode="discrete",
                                   discrete_step_cells=3), 2, np.random.default_rng(1))
        obs = np.zeros((2, 24), dtype=np.float32)
        obs[:, :3] = 0.5
        obs[:, 3:10] = -1
        obs[:, 8] = 1  # -Z is the only statically clear action.
        np.testing.assert_array_equal(sweep.actions({"obs": obs}, np.array([True, False]), MultiDiscrete([7])), [[5], [6]])
        obs[0, 15] = -1
        np.testing.assert_array_equal(sweep.actions({"obs": obs}, np.array([True, False]), MultiDiscrete([7])), [[6], [6]])

    def test_fixed_window_counts_missing_time_and_reports_paired_wins(self):
        episode = dict(episode_timesteps=50, patrol_mean_heat_pct=10, patrol_mean_cold_pct=60,
                       scenario="open", seed=101, episode=1, layout_hash="layout", start_state_hash="start",
                       coverage_pct=20, patrol_revisited_pct=0.5, time_limit=False,
                       hit_nfz=True, hit_obstacle=False, hit_teammate=False)
        episode.update(fixed_window_scores(episode, 100))
        self.assertEqual((episode["patrol_window_heat_pct"], episode["patrol_window_cold_pct"]), (5, 80))
        full = {**episode, "patrol_window_heat_pct": 6, "time_limit": True}
        report = patrol_report({("open", "a"): [episode], ("open", "sweep"): [full]},
                               [("PPO", "a"), ("sweep", "sweep")], [101], 90, 30)
        self.assertIn("PPO vs sweep: -1.00 pp window heat", report)
        self.assertIn("0/0/1 seed wins/ties/losses", report)
