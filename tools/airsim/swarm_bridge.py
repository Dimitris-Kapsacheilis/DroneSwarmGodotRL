"""Mirror a Godot swarm into AirSim and stream ROS or live depth OctoMaps."""

import argparse
import asyncio
import json
import logging
import math
import re
import struct
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
from pathlib import Path

if __package__:
    from .map_diagnostics import CameraScans, audit_arena
else:
    from map_diagnostics import CameraScans, audit_arena

MAX_DRONES = 256
MAX_VOXELS = 50_000
MAP_HEADER = struct.Struct("<4sIIfI")
MAP_LEAF = struct.Struct("<ffffI")
CHILDREN = [tuple((value >> shift) & 3 for shift in range(0, 8, 2)) for value in range(256)]
NONEMPTY_CHILDREN = [sum(child != 0 for child in children) for children in CHILDREN]
BRANCH_CHILDREN = [children.count(3) for children in CHILDREN]
LOG = logging.getLogger("swarm_bridge")


class ContextTracker:
    """Validate optional episode metadata within one mirror connection."""
    def __init__(self):
        self.sequence = -1
        self.episode = -1
        self.tick = -1
        self.seconds = -1.0
        self.layout = None

    def accept(self, sequence, context):
        if type(sequence) is not int or sequence <= self.sequence:
            raise ValueError("Repeated or invalid frame sequence")
        episode, tick = context.get("episode"), context.get("tick")
        seconds, layout = context.get("simulation_seconds"), context.get("layout_hash")
        if (type(episode) is not int or episode < 0 or type(tick) is not int or tick < 0
                or not isinstance(seconds, (float, int)) or not math.isfinite(seconds) or seconds < 0
                or not isinstance(layout, str) or not re.fullmatch(r"[0-9a-f]{64}", layout)):
            raise ValueError("Invalid episode context")
        if episode < self.episode or (episode == self.episode and (
                tick < self.tick or seconds < self.seconds or layout != self.layout)):
            raise ValueError("Stale or inconsistent episode context")
        self.sequence, self.episode, self.tick, self.seconds, self.layout = sequence, episode, tick, seconds, layout


def xyz(values):
    if not isinstance(values, (tuple, list)) or len(values) != 3:
        raise ValueError("A position must have three NED coordinates")
    vector = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in vector):
        raise ValueError("Non-finite NED position")
    return vector


def parse_drones(rows):
    if not isinstance(rows, list) or not 1 <= len(rows) <= MAX_DRONES:
        raise ValueError(f"Expected 1 to {MAX_DRONES} drones")
    drones = {}
    for row in rows:
        name, position, yaw = row["id"], xyz(row["position"]), float(row["yaw"])
        if not isinstance(name, str) or not re.fullmatch(r"[a-zA-Z0-9_]{1,48}", name) or name in drones:
            raise ValueError("Invalid or duplicate drone ID")
        if not math.isfinite(yaw):
            raise ValueError("Non-finite drone heading")
        target = xyz(row["waypoint"]) if "waypoint" in row else None
        drones[name] = (position, yaw, target)
    return drones


def pack_map(stream, revision, resolution, leaves, limit=MAX_VOXELS):
    occupied, free = [], []
    for north, east, down, size, state in leaves:
        target = occupied if state else free
        if len(target) < limit and size > 0 and all(map(math.isfinite, (north, east, down, size))):
            target.append(MAP_LEAF.pack(north, east, down, size, int(bool(state))))
    kept_free = min(len(free), limit - len(occupied))
    return MAP_HEADER.pack(b"OCM2", stream, revision, resolution, len(occupied) + kept_free) + b"".join(
        occupied + free[:kept_free]
    )


def octomap_binary_node_count(payload):
    """ROS sends the binary body without the node count required by a .bt file."""
    if not payload:
        return 0
    if len(payload) % 2:
        raise ValueError("Incomplete OctoMap child mask")
    pending = count = 1
    for offset in range(0, len(payload), 2):
        if pending == 0:
            raise ValueError("Trailing OctoMap child masks")
        low, high = payload[offset:offset + 2]
        count += NONEMPTY_CHILDREN[low] + NONEMPTY_CHILDREN[high]
        pending += BRANCH_CHILDREN[low] + BRANCH_CHILDREN[high] - 1
    if pending:
        raise ValueError("Incomplete OctoMap tree")
    return count


class Mirror:
    def __init__(self, origin, host, port, mock, arena=None):
        self.origin = origin
        self.host, self.port, self.mock = host, port, mock
        self.client = None
        self.arena = arena
        self.spawn_origins = {}
        self.active = set()
        self.last_poses = {}
        self.last_waypoints = {}

    def _client(self):
        if self.client is None:
            import airsim

            self.airsim = airsim
            client = airsim.MultirotorClient(ip=self.host, port=self.port, timeout_value=5)
            if not client.ping():
                raise RuntimeError("AirSim RPC did not answer")
            self.client = client
        return self.client

    def _pose(self, coordinates, yaw=0.0):
        return self.airsim.Pose(self.airsim.Vector3r(*coordinates), self.airsim.to_quaternion(0, 0, yaw))

    def update(self, mode, drones):
        if not self.mock:
            client = self._client()
        if mode == "roster":
            if self.arena and not self.mock and not self.arena.spawned:
                self.arena.spawn(client, self._pose, self.airsim.Vector3r, self.origin)
                LOG.info("Verified %d shared arena object transforms in AirSim", len(self.arena.layout["boxes"]))
            existing = set(client.listVehicles()) if not self.mock else set()
            for name, (position, _, _) in drones.items():
                if name in self.spawn_origins:
                    continue
                vehicle = f"Godot_{name}"
                if vehicle in existing:
                    raise RuntimeError(f"{vehicle} already exists. Restart AirSim before starting a new bridge server.")
                spawn = tuple(a + b for a, b in zip(position, self.origin))
                if not self.mock and not client.simAddVehicle(vehicle, "simpleflight", self._pose(spawn)):
                    raise RuntimeError(f"AirSim rejected {vehicle}; use a Multirotor build supporting simAddVehicle.")
                self.spawn_origins[name] = spawn
                LOG.info("Spawned %s at NED %s", vehicle, spawn)
            if not self.mock:
                # AirSim has no public removal API. Retire only mirrors owned by this process.
                for name in self.active - drones.keys():
                    client.simSetVehiclePose(self._pose((0, 0, 5000)), True, vehicle_name=f"Godot_{name}")
                    self.last_poses.pop(name, None)
            self.active = set(drones)
        elif drones.keys() != self.active:
            raise ValueError("Send a roster before changing drone IDs")

        for name, (position, yaw, _waypoint) in drones.items():
            if not self.mock:
                pose = (position, yaw)
                if mode == "state" and self.last_poses.get(name) == pose:
                    continue
                local = tuple(p + origin - spawn for p, origin, spawn in zip(position, self.origin, self.spawn_origins[name]))
                client.simSetVehiclePose(self._pose(local, yaw), True, vehicle_name=f"Godot_{name}")
                self.last_poses[name] = pose
        self.last_waypoints = {name: row[2] for name, row in drones.items()}


def start_ros_maps(topics, origin, limit, snapshots):
    import pyoctomap as octomap
    import rclpy
    from octomap_msgs.msg import Octomap

    rclpy.init()
    node = rclpy.create_node("godot_swarm_bridge")
    revisions = {}

    def receive(stream, msg):
        try:
            if not msg.binary or msg.id not in {"OcTree", "ColorOcTree"} or msg.resolution <= 0:
                raise ValueError("Expected a binary OcTree/ColorOcTree ROS message")
            if msg.header.frame_id.lstrip("/") not in {"map", "world"}:
                raise ValueError(f"Transform {msg.header.frame_id!r} to the shared map frame before publishing")
            body = bytes(value & 255 for value in msg.data)
            node_count = octomap_binary_node_count(body)
            header = (f"# Octomap OcTree binary file\nid OcTree\nsize {node_count}\n"
                      f"res {msg.resolution}\ndata\n").encode()
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "map.bt"
                path.write_bytes(header + body)
                tree = octomap.OcTree(msg.resolution)
                if not tree.readBinary(str(path)):
                    raise ValueError("Could not decode binary OctoMap")
            north, east, down = origin

            def leaves():
                # The mapper publishes north/east/up; the wire format is north/east/down.
                for leaf in tree.begin_leafs():
                    x, y, z = leaf.getCoordinate()
                    yield x - north, y - east, -z - down, leaf.getSize(), tree.isNodeOccupied(leaf)

            revision = revisions.get(stream, 0) + 1
            snapshots[stream] = (revision, pack_map(stream, revision, msg.resolution, leaves(), limit))
            revisions[stream] = revision
        except Exception as error:
            LOG.warning("Map stream %s: %s", stream, error)

    for stream, topic in topics:
        node.create_subscription(Octomap, topic, lambda msg, stream_id=stream: receive(stream_id, msg), 1)
        LOG.info("OctoMap stream %d: %s", stream, topic)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()

    def stop():
        if rclpy.ok():
            rclpy.shutdown()
        thread.join(timeout=3)
        node.destroy_node()

    return stop


async def serve(args, snapshots, live_map=None, arena=None, ros_publisher=None):
    from websockets.asyncio.server import serve as websocket_server
    from websockets.exceptions import ConnectionClosed

    loop = asyncio.get_running_loop()
    mirror = Mirror(tuple(args.origin), args.airsim_host, args.airsim_port, args.mock, arena)
    arena_fingerprint = arena.fingerprint if arena else ""
    worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="airsim")
    map_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="airsim-depth") if live_map else None
    map_boxes = tuple(arena.local_boxes_ned()) if live_map and arena else ()
    map_roster = ()
    camera_scans = {}
    active = False

    def captured_map(name, spawn, revision):
        hits = live_map.capture(f"Godot_{name}", spawn)
        if not hits:
            return None
        return pack_map(0, revision, live_map.resolution, live_map.leaves(), args.max_voxels)

    async def capture_maps():
        revision = 0
        index = 0
        next_warning = 0
        next_report = None
        next_ros_publish = 0.0
        audited_revision = -1
        audit = None
        while True:
            started = loop.time()
            if map_roster:
                scan_roster = map_roster
                if next_report is None:
                    next_report = started + args.map_report_interval
                name = scan_roster[index % len(scan_roster)]
                counts = camera_scans[name]
                index += 1
                try:
                    packet = await loop.run_in_executor(map_worker, captured_map, name, mirror.spawn_origins[name], revision + 1)
                    if packet:
                        counts.fused += 1
                        revision += 1
                        snapshots[0] = (revision, packet)
                        if revision == 1 or revision % 20 == 0:
                            LOG.info("Live OctoMap #%d: %s contributed, %d rendered leaves",
                                     revision, name, MAP_HEADER.unpack_from(packet)[4])
                    else:
                        counts.no_hits += 1
                except Exception as error:
                    counts.errors += 1
                    if started >= next_warning:
                        LOG.warning("Live OctoMap camera %s: %s", name, error)
                        next_warning = started + 5
                if ros_publisher and revision and started >= next_ros_publish:
                    try:
                        leaves = await loop.run_in_executor(
                            map_worker, ros_publisher.publish, live_map.tree, live_map.resolution, revision
                        )
                        LOG.info("Published live OctoMap #%d to %s (%d leaves)",
                                 revision, args.publish_ros_topic, leaves)
                    except Exception as error:
                        LOG.warning("Could not publish live OctoMap to ROS: %s", error)
                    next_ros_publish = loop.time() + 1 / args.publish_ros_hz
                if loop.time() >= next_report:
                    if map_boxes and audited_revision != revision:
                        audit = await loop.run_in_executor(map_worker, lambda: audit_arena(
                            live_map.leaves(), map_boxes, live_map.resolution))
                        audited_revision = revision
                    report_map(revision, map_roster or scan_roster, camera_scans, audit, args.map_report_json)
                    next_report = loop.time() + args.map_report_interval
            else:
                next_report = None
            await asyncio.sleep(max(0.01, 1 / args.map_hz - (loop.time() - started)))

    async def send_maps(socket):
        revisions = {}
        while True:
            for stream, (revision, packet) in snapshots.copy().items():
                if revisions.get(stream) != revision:
                    await socket.send(packet)
                    revisions[stream] = revision
            await asyncio.sleep(0.25)

    async def client(socket):
        nonlocal active, map_roster
        if active:
            await socket.send(json.dumps(dict(type="error", version=2, detail="One Godot controller is already connected.")))
            return
        active = True
        sender = None
        try:
            await socket.send(json.dumps(dict(type="hello", version=2, arena=arena_fingerprint,
                                              capabilities=["episode_context_v1"])))
            sender = asyncio.create_task(send_maps(socket))
            registered = False
            context_tracker = ContextTracker()
            async for payload in socket:
                if not isinstance(payload, str):
                    raise ValueError("Expected JSON control message")
                message = json.loads(payload)
                mode = message["type"]
                if message["version"] != 2 or mode not in {"roster", "state"} or mode == "state" and not registered:
                    raise ValueError("Expected a v2 roster followed by state updates")
                if message.get("arena", "") != arena_fingerprint:
                    raise ValueError("The Godot shared arena does not match the bridge")
                if "context" in message:
                    if not isinstance(message["context"], dict):
                        raise ValueError("Invalid episode context")
                    context_tracker.accept(message["seq"], message["context"])
                elif context_tracker.sequence >= 0:
                    raise ValueError("Episode context disappeared")
                rows = parse_drones(message["drones"])
                await loop.run_in_executor(worker, mirror.update, mode, rows)
                if mode == "roster":
                    map_roster = tuple(rows)
                    if live_map:
                        for name in map_roster:
                            camera_scans.setdefault(name, CameraScans())
                registered = True
                if args.trace_jsonl:
                    with Path(args.trace_jsonl).open("a", encoding="utf-8") as trace:
                        trace.write(json.dumps({"authority": "godot_mirror", "mock": args.mock,
                                                "packet": message, "ack_sequence": message["seq"]}) + "\n")
                await socket.send(json.dumps(dict(type="ack", version=2, seq=message["seq"], count=len(rows),
                                                  waypoints=sum(row[2] is not None for row in rows.values()), mock=args.mock)))
        except ConnectionClosed:
            pass
        except Exception as error:
            LOG.warning("Bridge connection: %s", error)
            try:
                await socket.send(json.dumps(dict(type="error", version=2, detail=str(error)[:400])))
            except ConnectionClosed:
                pass
        finally:
            map_roster = ()
            if sender:
                sender.cancel()
                await asyncio.gather(sender, return_exceptions=True)
            active = False

    try:
        async with websocket_server(client, args.host, args.port, max_size=128 * 1024, compression=None):
            LOG.info("Listening at ws://%s:%d (%s)", args.host, args.port, "mock" if args.mock else "AirSim")
            if live_map:
                LOG.info("Live depth mapping: %.2f m voxels, %.1f m range, up to %.1f scans/sec shared across the swarm, %ds timeout",
                         args.map_resolution, args.map_range, args.map_hz, args.map_timeout)
                await capture_maps()
            else:
                await asyncio.Future()
    finally:
        worker.shutdown(cancel_futures=True)
        if map_worker:
            map_worker.shutdown(cancel_futures=True)


def report_map(revision, roster, scans, audit, json_path):
    contributing = sum(scans[name].fused > 0 for name in roster)
    summary = ", ".join(f"{name}={scans[name].fused}/{scans[name].attempts}"
                        f" (no hits {scans[name].no_hits}, errors {scans[name].errors})" for name in roster)
    LOG.info("OctoMap #%d cameras: %d/%d contributed | fused/attempted: %s",
             revision, contributing, len(roster), summary)
    if audit is not None:
        summary = ", ".join(f"{name}={counts['false_free']}/{counts['boundary_free']}/{counts['surface_occupied']}"
                            for name, counts in audit['boxes'].items())
        LOG.info("OctoMap #%d arena audit: %d false-free / %d free leaves | "
                 "per box false-free/boundary-free/surface-occupied: %s",
                 revision, audit['false_free'], audit['free_leaves'], summary)
    if json_path:
        payload = dict(revision=revision, active_drones=roster, contributing_drones=contributing,
                       cameras={name: dict(asdict(counts), attempted=counts.attempts) for name, counts in scans.items()},
                       arena_audit=audit)
        try:
            json_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        except OSError as error:
            LOG.warning("Could not write OctoMap report: %s", error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="WebSocket listen interface. Keep local for simulator use.")
    parser.add_argument("--port", type=int, default=9080)
    parser.add_argument("--airsim-host", default="127.0.0.1")
    parser.add_argument("--airsim-port", type=int, default=41451)
    parser.add_argument("--origin", nargs=3, type=float, metavar=("N", "E", "D"))
    parser.add_argument("--octomap-topic", action="append", metavar="STREAM=/TOPIC")
    parser.add_argument("--max-voxels", type=int, default=MAX_VOXELS)
    parser.add_argument("--live-map", action="store_true", help="Build one map from AirSim depth cameras, without ROS.")
    parser.add_argument("--publish-ros-topic", metavar="/TOPIC",
                        help="Also publish the live depth map as a ROS OctoMap for RViz.")
    parser.add_argument("--publish-ros-hz", type=float, default=1.0,
                        help="Maximum ROS OctoMap publish rate (default: 1 Hz).")
    parser.add_argument("--shared-arena", action="store_true", help="Spawn the same fixed box arena as Godot.")
    parser.add_argument("--arena-asset", help="Optionally override the AirSim cube mesh (default Cube or SM_Cube).")
    parser.add_argument("--arena-cube-size", type=float, default=1.0, help="Unscaled cube edge length in meters.")
    parser.add_argument("--map-resolution", type=float, default=0.75, help="Live OctoMap leaf size in meters.")
    parser.add_argument("--map-range", type=float, default=35.0, help="Maximum live depth ray length in meters.")
    parser.add_argument("--map-hz", type=float, default=4.0, help="Total depth capture rate, shared across all drones.")
    parser.add_argument("--map-stride", type=int, default=4, help="Sample one pixel every N rows and columns.")
    parser.add_argument("--map-timeout", type=int, default=20, help="Depth camera RPC timeout in seconds.")
    parser.add_argument("--map-report-interval", type=float, default=10.0, help="Seconds between live map reports.")
    parser.add_argument("--map-report-json", type=Path, help="Optional path for the latest live map diagnostics.")
    parser.add_argument("--without-map", action="store_true", help="Do not import ROS; still mirror drones.")
    parser.add_argument("--mock", action="store_true", help="Run without AirSim or ROS and send sample map layers.")
    parser.add_argument("--trace-jsonl", help="Append received mirror packets and acknowledgments to a local trace.")
    args = parser.parse_args()
    arena = None
    try:
        if args.shared_arena:
            from shared_arena import SharedArena

            if not math.isfinite(args.arena_cube_size) or args.arena_cube_size <= 0.0:
                raise ValueError("--arena-cube-size must be finite and positive")
            arena = SharedArena(asset=args.arena_asset, cube_size=args.arena_cube_size)
        args.origin = xyz(args.origin if args.origin is not None else (arena.origin if arena else (0, 0, 0)))
        topics = [(int(pair.split("=", 1)[0]), pair.split("=", 1)[1])
                  for pair in args.octomap_topic or ["0=/octo_full"]]
        if len({stream for stream, _ in topics}) != len(topics) or any(
            not 0 <= stream <= MAX_DRONES or not topic.startswith("/") for stream, topic in topics
        ):
            raise ValueError("OctoMap streams must have distinct IDs 0-256 and absolute topic names")
        if not 1 <= args.max_voxels <= MAX_VOXELS:
            raise ValueError(f"--max-voxels must be 1 to {MAX_VOXELS}")
        if args.live_map and (args.mock or args.without_map or args.octomap_topic):
            raise ValueError("--live-map is separate from --mock, --without-map and ROS topics")
        if args.publish_ros_topic and (not args.live_map or not args.publish_ros_topic.startswith("/")):
            raise ValueError("--publish-ros-topic requires --live-map and an absolute topic name")
        if not math.isfinite(args.publish_ros_hz) or not 0.1 <= args.publish_ros_hz <= 10:
            raise ValueError("--publish-ros-hz must be between 0.1 and 10")
        if args.map_report_json and not args.live_map:
            raise ValueError("--map-report-json requires --live-map")
        if not math.isfinite(args.map_report_interval) or args.map_report_interval < 1:
            raise ValueError("--map-report-interval must be at least one second")
        if not 1 <= args.map_timeout <= 120:
            raise ValueError("--map-timeout must be 1 to 120 seconds")
        if not (0.25 <= args.map_resolution <= 5 and 2 <= args.map_range <= 100 and
                0.1 <= args.map_hz <= 20 and 1 <= args.map_stride <= 32):
            raise ValueError("Expected map resolution 0.25-5 m, range 2-100 m, rate 0.1-20 Hz and stride 1-32")
    except (ValueError, IndexError, OSError) as error:
        parser.error(str(error))
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    snapshots = {}
    stop = None
    ros_publisher = None
    ros_publisher_stop = None
    live_map = None
    if args.mock:
        for stream in (0, 1):
            rows = [(-8.0 - stream * 3, 10.0, -2.0, 2.0, 1),
                    (-8.0 - stream * 3, 14.0, -2.0, 2.0, 0)]
            snapshots[stream] = (1, pack_map(stream, 1, 2.0, rows))
    elif args.live_map:
        from live_octomap import LiveDepthMap

        live_map = LiveDepthMap(args.airsim_host, args.airsim_port, args.origin,
                                args.map_resolution, args.map_range, args.map_stride,
                                arena.bounds if arena else None, timeout=args.map_timeout)
        if args.publish_ros_topic:
            from ros_octomap import LiveOctomapPublisher

            ros_publisher = LiveOctomapPublisher(args.publish_ros_topic)
            ros_publisher_stop = ros_publisher.close
    elif not args.without_map:
        stop = start_ros_maps(topics, args.origin, args.max_voxels, snapshots)
    try:
        asyncio.run(serve(args, snapshots, live_map, arena, ros_publisher))
    except KeyboardInterrupt:
        pass
    finally:
        if stop:
            stop()
        if ros_publisher_stop:
            ros_publisher_stop()


if __name__ == "__main__":
    main()
