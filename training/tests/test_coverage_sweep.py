import unittest

import numpy as np
from gymnasium.spaces import MultiDiscrete

from coverage_sweep import BoustrophedonCoverage, OFFSETS, sweep_targets


class CoverageSweepTest(unittest.TestCase):
    def test_sweep_partitions_lanes_and_alternates(self):
        targets = sweep_targets([12, 8, 12], 3, 5)
        self.assertEqual(len(targets), 3)
        self.assertEqual(targets[0][0][0], 0)
        self.assertEqual(targets[0][1][0], 11)
        self.assertEqual(targets[0][3][0], 0)
        self.assertEqual(len(set(map(tuple, sum(targets, [])))), len(sum(targets, [])))
        self.assertTrue(all(0 <= x < 12 and 0 <= y < 8 and 0 <= z < 12
                            for x, y, z in sum(targets, [])))

    def test_only_available_actions_and_busy_hold(self):
        policy = BoustrophedonCoverage(dict(mission='coverage', action_mode='adjacent26', grid_size=[12, 8, 12]), 2)
        obs = np.zeros((2, 138), dtype=np.float32)
        obs[:, -27 + 0] = 1
        actions = policy.actions({'obs': obs}, np.array([True, False]), MultiDiscrete([27]))
        self.assertEqual(actions[:, 0].tolist(), [0, 6])
        self.assertEqual(len(set(map(tuple, OFFSETS))), 27)

    def test_cleanup_moves_toward_frontier_after_sweep(self):
        policy = BoustrophedonCoverage(dict(mission='coverage', action_mode='adjacent26', grid_size=[12, 8, 12],
                                          observation_distance_scale=12), 1)
        policy.index[0] = len(policy.targets[0])
        obs = np.zeros((1, 138), dtype=np.float32)
        obs[0, :3] = [2.5/12, 2.5/8, 2.5/12]
        obs[0, 8:17] = [0.25, 0, 0, 1, 1, 1, 1, 1, 1]
        obs[0, -27] = 1
        action = policy.actions({'obs': obs}, np.array([True]), MultiDiscrete([27]))
        self.assertEqual(action[0, 0], 0)
        self.assertIsNotNone(policy.cleanup_target[0])

    def test_live_resume_joins_nearest_endpoint(self):
        policy = BoustrophedonCoverage(dict(mission='coverage', action_mode='adjacent26', grid_size=[12, 8, 12]), 2)
        obs = np.zeros((2, 138), dtype=np.float32)
        target = policy.targets[0][-1]
        obs[0, :3] = (np.array(target) + 0.5) / policy.grid
        policy.resume_near({'obs': obs})
        self.assertEqual(policy.index[0], len(policy.targets[0]) - 1)

    def test_live_resume_joins_lane_middle(self):
        policy = BoustrophedonCoverage(dict(mission='coverage', action_mode='adjacent26', grid_size=[30, 12, 12]), 1)
        obs = np.zeros((1, 138), dtype=np.float32)
        end = policy.targets[0][1]
        obs[0, :3] = (np.array([15, end[1], end[2]]) + 0.5) / policy.grid
        policy.resume_near({'obs': obs})
        self.assertEqual(policy.index[0], 1)

    def test_routes_around_known_obstacle(self):
        policy = BoustrophedonCoverage(dict(mission='coverage', action_mode='adjacent26', grid_size=[5, 3, 5]), 1)
        policy.blocked[0].add((2, 1, 2))
        cell = (1, 1, 2)
        neighbors = [(1, 1, 1), (1, 1, 3), (1, 0, 2), (1, 2, 2), (0, 1, 2)]
        step = policy.next_cell(0, cell, (3, 1, 2), neighbors)
        self.assertIn(step, neighbors)
        self.assertNotIn((2, 1, 2), policy.paths[0])
