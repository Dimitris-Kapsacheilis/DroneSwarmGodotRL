"""Publish the live AirSim tree as a standard ROS OctoMap message."""

import array
import tempfile
from pathlib import Path


class LiveOctomapPublisher:
    def __init__(self, topic):
        import rclpy
        from octomap_msgs.msg import Octomap

        self.rclpy = rclpy
        self.Octomap = Octomap
        self.owns_context = not rclpy.ok()
        if self.owns_context:
            rclpy.init()
        self.node = rclpy.create_node("airsim_live_octomap")
        self.publisher = self.node.create_publisher(Octomap, topic, 1)
        self.topic = topic

    def publish(self, source_tree, resolution, revision):
        import pyoctomap

        # RViz uses right-handed ENU coordinates: x=east, y=north, z=up.
        # The shared AirSim tree is NED, so rotate each leaf into ENU.
        tree = pyoctomap.OcTree(resolution)
        for leaf in source_tree.begin_leafs():
            north, east, down = leaf.getCoordinate()
            tree.updateNode((east, north, -down), source_tree.isNodeOccupied(leaf))

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "live_map.bt"
            if not tree.writeBinary(str(path)):
                raise RuntimeError("Could not serialize the live OctoMap for ROS")
            body = path.read_bytes().split(b"\ndata\n", 1)[1]

        message = self.Octomap()
        message.header.frame_id = "map"
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.id = "OcTree"
        message.binary = True
        message.resolution = resolution
        message.data = array.array("b", body)
        self.publisher.publish(message)
        self.rclpy.spin_once(self.node, timeout_sec=0.0)
        return tree.getNumLeafNodes()

    def close(self):
        self.node.destroy_node()
        if self.owns_context and self.rclpy.ok():
            self.rclpy.shutdown()
