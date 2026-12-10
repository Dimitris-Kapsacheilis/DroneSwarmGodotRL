"""Measure live scans against the shared arena without changing the map."""

from dataclasses import dataclass


@dataclass
class CameraScans:
    fused: int = 0
    no_hits: int = 0
    errors: int = 0

    @property
    def attempts(self):
        return self.fused + self.no_hits + self.errors


def audit_arena(leaves, boxes, resolution):
    per_box = {name: dict(false_free=0, boundary_free=0, surface_occupied=0) for name, _, _ in boxes}
    bounds = [(name, tuple(c - d / 2 for c, d in zip(center, dimensions)),
               tuple(c + d / 2 for c, d in zip(center, dimensions)))
              for name, center, dimensions in boxes]
    result = dict(false_free=0, free_leaves=0, occupied_leaves=0, boxes=per_box, examples=[])
    for north, east, down, size, occupied in leaves:
        result['occupied_leaves' if occupied else 'free_leaves'] += 1
        point = (north, east, down)
        # Require a full voxel inside the solid, allowing a finest-cell margin for discretization.
        margin = max(resolution, size / 2)
        deep_boxes = []
        for name, lo, hi in bounds:
            clearance = min(north - lo[0], hi[0] - north, east - lo[1], hi[1] - east,
                            down - lo[2], hi[2] - down)
            counts = per_box[name]
            if occupied and abs(clearance) <= resolution:
                counts['surface_occupied'] += 1
            elif not occupied and clearance > margin:
                counts['false_free'] += 1
                deep_boxes.append(name)
            elif not occupied and clearance >= 0:
                counts['boundary_free'] += 1
        if deep_boxes:
            result['false_free'] += 1
            if len(result['examples']) < 10:
                result['examples'].append(dict(ned=point, size=size, boxes=deep_boxes))
    return result
