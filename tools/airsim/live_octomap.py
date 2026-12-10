"""Build a shared occupancy tree from simulated AirSim depth cameras."""

import math

import numpy as np


def depth_planar_hits(depth, width, height, horizontal_fov, stride, max_range, near=1.0):
    """Unproject sampled pixel centers into forward/right/down camera coordinates."""
    if width <= 0 or height <= 0 or not 0 < horizontal_fov < 180:
        raise ValueError("Invalid AirSim depth camera geometry")
    image = np.asarray(depth, dtype=np.float64).reshape(height, width)
    focal = (width / 2) / math.tan(math.radians(horizontal_fov) / 2)
    sampled = image[::stride, ::stride]
    ys, xs = np.nonzero(np.isfinite(sampled) & (sampled >= near) & (sampled <= max_range))
    forward = sampled[ys, xs]
    right = (xs * stride - (width - 1) / 2) * forward / focal
    down = (ys * stride - (height - 1) / 2) * forward / focal
    hits = np.column_stack((forward, right, down))
    return hits[np.einsum("ij,ij->i", hits, hits) <= max_range * max_range]


def rotate_to_ned(points, quaternion):
    q = np.asarray(quaternion, dtype=np.float64)
    length = np.linalg.norm(q)
    if not math.isfinite(length) or length <= 0:
        raise ValueError("Invalid AirSim camera orientation")
    q = q / length
    twice_cross = 2 * np.cross(q[:3], points)
    return points + q[3] * twice_cross + np.cross(q[:3], twice_cross)


class LiveDepthMap:
    def __init__(self, host, port, origin, resolution, max_range, stride, arena_size=None, timeout=20):
        import airsim
        import pyoctomap

        self.airsim = airsim
        self.host = host
        self.port = port
        self.origin = np.asarray(origin, dtype=np.float64)
        self.resolution = resolution
        self.max_range = max_range
        self.stride = stride
        self.timeout = timeout
        self.bounds = None
        if arena_size is not None:
            east, up, south = arena_size
            self.bounds = (np.array((-south, 0.0, -up)) - 0.05, np.array((0.0, east, 1.0)) + 0.05)
        self.tree = pyoctomap.OcTree(resolution)
        self.client = None
        self.fov = {}

    def capture(self, name, spawn_origin):
        if self.client is None:
            self.client = self.airsim.MultirotorClient(ip=self.host, port=self.port, timeout_value=self.timeout)
        if name not in self.fov:
            self.fov[name] = self.client.simGetCameraInfo("0", vehicle_name=name).fov
        request = self.airsim.ImageRequest("0", self.airsim.ImageType.DepthPlanar, True, False)
        replies = self.client.simGetImages([request], vehicle_name=name)
        if len(replies) != 1 or not replies[0].image_data_float:
            raise RuntimeError(f"No depth image from {name}")
        frame = replies[0]
        points = depth_planar_hits(frame.image_data_float, frame.width, frame.height,
                                   self.fov[name], self.stride, self.max_range)
        if not len(points):
            return 0
        p, q = frame.camera_position, frame.camera_orientation
        # Camera positions are relative to the vehicle's AirSim spawn origin.
        center = np.asarray((p.x_val, p.y_val, p.z_val)) + spawn_origin - self.origin
        if not np.isfinite(center).all():
            raise ValueError("Invalid AirSim depth camera position")
        hits = rotate_to_ned(points, (q.x_val, q.y_val, q.z_val, q.w_val)) + center
        if self.bounds is not None:
            lower, upper = self.bounds
            hits = hits[np.all((hits >= lower) & (hits <= upper), axis=1)]
        if not len(hits):
            return 0
        # Valid endpoints add occupied evidence, and cells along each ray add
        # free evidence. Pixels with no return stay unknown.
        self.tree.insertPointCloud(hits, center)
        return len(hits)

    def leaves(self):
        for leaf in self.tree.begin_leafs():
            north, east, down = leaf.getCoordinate()
            yield north, east, down, leaf.getSize(), self.tree.isNodeOccupied(leaf)
