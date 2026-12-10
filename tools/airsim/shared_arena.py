"""Spawn the boxes from the same arena manifest used by Godot."""

import hashlib
import json
import math
import re
from pathlib import Path

LAYOUT_PATH = Path(__file__).resolve().parents[2] / "scenes" / "airsim" / "shared_arena.json"
PREFIX = "GodotArena_"


class SharedArena:
    def __init__(self, path=LAYOUT_PATH, asset=None, cube_size=1.0):
        body = path.read_bytes()
        self.layout = json.loads(body)
        self.fingerprint = hashlib.sha256(body).hexdigest()
        self.origin = tuple(self.layout["origin_ned"])
        self.asset = asset
        self.cube_size = cube_size
        self.spawned = False
        self.bounds = self.layout["size"]

    def boxes_ned(self, origin):
        for name, local_center, dimensions in self.local_boxes_ned():
            center = tuple(a + b for a, b in zip(origin, local_center))
            scale = tuple(length / self.cube_size for length in dimensions)
            yield PREFIX + name, center, scale

    def local_boxes_ned(self):
        seen = set()
        for box in self.layout["boxes"]:
            name = box["id"]
            if not re.fullmatch(r"[a-zA-Z0-9_]+", name) or name in seen:
                raise ValueError(f"Invalid or duplicate shared arena box: {name}")
            seen.add(name)
            east, up, south = box["center"]
            width, height, depth = box["size"]
            if not all(math.isfinite(value) for value in (east, up, south, width, height, depth)) or min(width, height, depth) <= 0:
                raise ValueError(f"Invalid shared arena box dimensions: {name}")
            yield name, (-south, east, -up), (depth, width, height)

    def spawn(self, client, make_pose, make_vector, origin):
        if self.spawned:
            return
        assets = set(client.simListAssets())
        cube = self.asset or next((name for name in ("Cube", "SM_Cube") if name in assets), None)
        if cube not in assets:
            raise RuntimeError("AirSim has no matching cube mesh. Supply its asset name with --arena-asset.")
        if client.simListSceneObjects("^GodotArena_.*"):
            raise RuntimeError("Old shared arena objects are still in AirSim. Restart AirSim and the bridge together.")
        created = []
        try:
            for name, center, scale in self.boxes_ned(origin):
                actual = client.simSpawnObject(name, cube, make_pose(center), make_vector(*scale), False, False)
                if not actual:
                    raise RuntimeError(f"AirSim did not spawn {name}")
                created.append(actual)
                obj_position = client.simGetObjectPose(actual).position
                obj_scale = client.simGetObjectScale(actual)
                for measured, expected in ((obj_position, center), (obj_scale, scale)):
                    components = (measured.x_val, measured.y_val, measured.z_val)
                    if not all(math.isclose(a, b, abs_tol=0.02) for a, b in zip(components, expected)):
                        raise RuntimeError(f"AirSim transform verification failed for {actual}")
        except Exception:
            for name in created:
                try:
                    client.simDestroyObject(name)
                except Exception:
                    pass
            raise
        self.spawned = True
