import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from tools.airsim.live_octomap import depth_planar_hits, rotate_to_ned
from tools.airsim.map_diagnostics import CameraScans, audit_arena
from tools.airsim.shared_arena import SharedArena
from tools.airsim.swarm_bridge import report_map


class LiveOctomapTest(unittest.TestCase):
    def test_depth_projection_handles_center_and_off_axis_pixels(self):
        image = np.array([[0, 0, 0], [0, 3, 3], [0, 3, 0]])
        points = depth_planar_hits(image, 3, 3, 90, 1, 5)
        np.testing.assert_allclose(points, [[3, 0, 0], [3, 2, 0], [3, 0, 2]], atol=1e-8)

    def test_invalid_depth_out_of_range_and_self_hits_stay_unknown(self):
        image = np.array([[5, np.inf, np.nan], [0.2, 5, -2], [65504, 0, 65504]])
        points = depth_planar_hits(image, 3, 3, 90, 1, 6)
        np.testing.assert_allclose(points, [[5, 0, 0]])

    def test_vehicle_yaw_rotates_forward_rays_without_flipping_down(self):
        point = np.array([[2, 0, 1]])
        yaw = (0, 0, math.sqrt(0.5), math.sqrt(0.5))
        np.testing.assert_allclose(rotate_to_ned(point, yaw), [[0, 2, 1]], atol=1e-8)

    def test_arena_audit_distinguishes_wall_interiors_and_boundary_voxels(self):
        boxes = tuple(SharedArena().local_boxes_ned())
        leaves = iter([
            (-1.125, 15, -4, 0.75, False),  # North wall interior.
            (-0.375, 15, -4, 0.75, False),  # Within one finest voxel of a face.
            (-1.125, 15, -4, 3.0, False),   # Coarse voxel straddles the wall.
            (-2.375, 15, -4, 0.75, True),   # Surface return, just outside the wall.
            (-5, 15, -4, 0.75, False),      # Free air.
            (-5, 15, 0.5, 0.75, False),    # The floor has no interior at this margin.
        ])
        audit = audit_arena(leaves, boxes, 0.75)
        self.assertEqual(audit['false_free'], 1)
        self.assertEqual(audit['free_leaves'], 5)
        self.assertEqual(audit['boxes']['NorthWall'], dict(false_free=1, boundary_free=2, surface_occupied=1))
        self.assertEqual(audit['boxes']['Floor']['boundary_free'], 1)
        self.assertEqual(audit['examples'][0]['ned'], (-1.125, 15, -4))

    def test_arena_audit_only_counts_a_free_leaf_once_in_overlapping_boxes(self):
        boxes = (("A", (0, 0, 0), (4, 4, 4)), ("B", (0, 0, 0), (4, 4, 4)))
        audit = audit_arena([(0, 0, 0, 0.75, False)], boxes, 0.75)
        self.assertEqual(audit['false_free'], 1)
        self.assertEqual(audit['examples'][0]['boxes'], ["A", "B"])

    def test_report_distinguishes_fused_empty_and_failed_scans(self):
        scans = {"Drone_0": CameraScans(2, 3, 4), "Drone_1": CameraScans(),
                 "Retired": CameraScans(6)}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "report.json"
            with self.assertLogs("swarm_bridge", level="INFO") as logs:
                report_map(8, ("Drone_0", "Drone_1"), scans, None, path)
            report = json.loads(path.read_text(encoding="utf-8"))
        self.assertIn("1/2 contributed", logs.output[0])
        self.assertEqual(report['contributing_drones'], 1)
        self.assertEqual(report['cameras']['Drone_0'], dict(fused=2, no_hits=3, errors=4, attempted=9))
        self.assertEqual(report['cameras']['Drone_1']['attempted'], 0)
        self.assertIsNone(report['arena_audit'])
