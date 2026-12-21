import unittest
from types import SimpleNamespace
from unittest.mock import Mock, call

from tools.airsim.shared_arena import SharedArena
from tools.airsim.swarm_bridge import ContextTracker, MAP_HEADER, MAP_LEAF, Mirror, octomap_binary_node_count, pack_map, parse_drones


class AirSimProtocolTest(unittest.TestCase):
    def test_episode_context_rejects_stale_frames_and_layout_changes(self):
        tracker = ContextTracker()
        context = dict(episode=1, tick=4, simulation_seconds=0.1, layout_hash="a" * 64)
        tracker.accept(1, context)
        for sequence, changed in ((1, context), (2, dict(context, tick=3)),
                                  (2, dict(context, layout_hash="b" * 64)),
                                  (2, dict(context, episode=0))):
            with self.assertRaises(ValueError):
                tracker.accept(sequence, changed)
        tracker.accept(2, dict(context, episode=2, tick=0, simulation_seconds=0, layout_hash="b" * 64))

    def test_octomap_node_count_counts_branches_and_both_leaf_states(self):
        body = bytes([0b00000011, 0, 0b00001001, 0])
        self.assertEqual(octomap_binary_node_count(body), 4)
        self.assertEqual(octomap_binary_node_count(b""), 0)
        with self.assertRaises(ValueError):
            octomap_binary_node_count(body[:2])
        with self.assertRaises(ValueError):
            octomap_binary_node_count(body + b"\x00\x00")

    def test_map_packet_preserves_stream_revision_states_and_leaf_sizes(self):
        data = pack_map(3, 5, 0.5, [(1, 2, 3, 0.5, 0), (4, 5, 6, 2.0, 1)])
        self.assertEqual(MAP_HEADER.unpack_from(data), (b"OCM2", 3, 5, 0.5, 2))
        self.assertEqual(list(MAP_LEAF.iter_unpack(data[MAP_HEADER.size:])), [(4, 5, 6, 2, 1), (1, 2, 3, 0.5, 0)])

    def test_roster_spawns_world_positions_and_then_updates_vehicle_local_poses(self):
        mirror = Mirror((10, 20, 1), "127.0.0.1", 41451, False)
        mirror.client = client = Mock()
        client.listVehicles.return_value = []
        client.simAddVehicle.return_value = True
        mirror._pose = lambda position, yaw=0: (position, yaw)
        roster = parse_drones([
            {"id": "Drone_0", "position": [-4, 5, -2], "yaw": 0.5},
            {"id": "Drone_1", "position": [-7, 2, -3], "yaw": 0},
        ])
        mirror.update("roster", roster)
        self.assertEqual(client.simAddVehicle.call_args_list, [
            call("Godot_Drone_0", "simpleflight", ((6, 25, -1), 0.0)),
            call("Godot_Drone_1", "simpleflight", ((3, 22, -2), 0.0)),
        ])
        roster["Drone_0"] = ((-5, 7, -2), 0.5, (-8, 8, -2))
        mirror.update("state", roster)
        client.simSetVehiclePose.assert_any_call(((-1, 2, 0), 0.5), True, vehicle_name="Godot_Drone_0")
        self.assertEqual(mirror.last_waypoints["Drone_0"], (-8, 8, -2))
        pose_calls = client.simSetVehiclePose.call_count
        roster["Drone_0"] = ((-5, 7, -2), 0.5, (-9, 8, -2))
        mirror.update("state", roster)
        self.assertEqual(client.simSetVehiclePose.call_count, pose_calls)
        self.assertEqual(mirror.last_waypoints["Drone_0"], (-9, 8, -2))
        mirror.update("roster", {"Drone_0": roster["Drone_0"]})
        client.simSetVehiclePose.assert_any_call(((0, 0, 5000), 0.0), True, vehicle_name="Godot_Drone_1")

    def test_shared_arena_maps_box_centers_and_dimensions_to_airsim(self):
        arena = SharedArena()
        client = Mock()
        client.simListAssets.return_value = ["Cube"]
        client.simListSceneObjects.return_value = []
        positions, scales = {}, {}

        def vector(x, y, z):
            return SimpleNamespace(x_val=x, y_val=y, z_val=z)

        def spawn(name, asset, center, scale, physics, blueprint):
            self.assertEqual(asset, "Cube")
            self.assertFalse(physics or blueprint)
            positions[name], scales[name] = vector(*center), scale
            return name

        client.simSpawnObject.side_effect = spawn
        client.simGetObjectPose.side_effect = lambda name: SimpleNamespace(position=positions[name])
        client.simGetObjectScale.side_effect = scales.__getitem__
        arena.spawn(client, tuple, vector, arena.origin)
        arena.spawn(client, tuple, vector, arena.origin)
        self.assertEqual(len(positions), 5)
        self.assertEqual(client.simSpawnObject.call_count, 5)
        self.assertEqual(positions["GodotArena_Floor"], vector(-15, 15, -119.5))
        self.assertEqual(scales["GodotArena_NorthWall"], vector(2, 26, 8))
