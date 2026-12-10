"""Publish a small, synthetic ROS OctoMap for a bridge integration check."""

import argparse
import array
import tempfile
from pathlib import Path

import pyoctomap
import rclpy
from octomap_msgs.msg import Octomap


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/octo_full")
    args = parser.parse_args()
    tree = pyoctomap.OcTree(2.0)
    tree.updateNode((-7.0, 11.0, 3.0), 10.0)
    tree.updateNode((-7.0, 15.0, 3.0), -10.0)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "fixture.bt"
        if not tree.writeBinary(str(path)):
            raise RuntimeError("Cannot write the fixture OctoMap")
        payload = path.read_bytes().split(b"\ndata\n", 1)[1]
    rclpy.init()
    node = rclpy.create_node("godot_bridge_test_map")
    publisher = node.create_publisher(Octomap, args.topic, 1)
    article = Octomap()
    article.header.frame_id = "map"
    article.id = "OcTree"
    article.binary = True
    article.resolution = 2.0
    article.data = array.array("b", payload)
    node.create_timer(0.5, lambda: publisher.publish(article))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
