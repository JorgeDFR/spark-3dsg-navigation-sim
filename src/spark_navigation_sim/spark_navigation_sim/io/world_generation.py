"""Build a small deterministic world from a static mesh-place edge."""

import argparse
import json
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
from math import atan2, cos, dist, isfinite, pi, radians, tan
from pathlib import Path
from tempfile import mkdtemp

import numpy as np
import yaml
from shapely.geometry import LineString, MultiPoint, Polygon
from shapely.ops import unary_union

from .graph_io import load_snapshot, validate_world_binding
from .scenario_schema import InputError

OUTPUT_ROOT = Path("/home/spark/output")
LAYER = "MESH_PLACES"
BUFFER_QUADRANT_SEGMENTS = 16


@dataclass(frozen=True)
class Settings:
    floor_z: float
    floor_tolerance: float = 0.08
    maximum_floor_slope_deg: float = 15.0
    footprint_radius: float = 0.30
    margin: float = 0.02
    robot_height: float = 0.65
    min_length: float = 0.5
    max_length: float = 1.5

    @property
    def radius(self):
        return self.footprint_radius + self.margin


class MeshClearance:
    """Check entire swept footprint against locally projected mesh triangles."""

    def __init__(self, vertices, faces, settings: Settings):
        self.settings = settings
        if not len(faces) or not len(vertices):
            raise InputError("mesh has no triangles")
        if not np.isfinite(vertices).all() or np.any(faces < 0) or np.any(faces >= len(vertices)):
            raise InputError("mesh has non-finite vertices or invalid triangle indices")
        low = settings.floor_z - settings.floor_tolerance
        high = settings.floor_z + settings.floor_tolerance + settings.robot_height
        # Cull faces strictly outside the vertical band before classifying floor faces.
        heights = vertices[:, 2][faces]
        keep = (heights.max(axis=1) >= low) & (heights.min(axis=1) <= high)
        triangles = vertices[faces[keep]]
        normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
        nz = np.abs(normals[:, 2])
        self.floor = (
            (nz > 1e-12)
            & (np.linalg.norm(normals[:, :2], axis=1) <= nz * tan(radians(settings.maximum_floor_slope_deg)))
            & (np.abs(triangles[:, :, 2] - settings.floor_z) <= settings.floor_tolerance).all(axis=1)
        )
        self.xy = triangles[:, :, :2]
        self.triangles = triangles
        self.lower = self.xy.min(axis=1)
        self.upper = self.xy.max(axis=1)

    def check(self, start, goal) -> str:
        # Inflate the polygonal buffer so its chords enclose the round footprint.
        outer_radius = self.settings.radius / cos(pi / (4 * BUFFER_QUADRANT_SEGMENTS))
        swept = LineString([start[:2], goal[:2]]).buffer(
            outer_radius, quad_segs=BUFFER_QUADRANT_SEGMENTS
        )
        xmin, ymin, xmax, ymax = swept.bounds
        local = (
            (self.upper[:, 0] >= xmin) & (self.lower[:, 0] <= xmax)
            & (self.upper[:, 1] >= ymin) & (self.lower[:, 1] <= ymax)
        )
        # Use the complete projection of any candidate obstacle face. Even a vertical
        # wall projects to a line and must block the swept disk.
        for triangle in self.xy[local & ~self.floor]:
            if MultiPoint(triangle).convex_hull.intersects(swept):
                return "obstacle"
        floor_faces = self.triangles[local & self.floor]
        for component in floor_components(floor_faces):
            support = unary_union([Polygon(face[:, :2]) for face in component])
            if support.covers(swept):
                return "clear"
        return "missing_floor_support"


def floor_components(faces):
    """Group triangles sharing a 3D edge so disconnected surfaces cannot fill a gap."""
    by_edge = defaultdict(list)
    face_edges = []
    for index, face in enumerate(faces):
        points = [tuple(point) for point in face]
        edges = [tuple(sorted((a, b))) for a, b in zip(points, points[1:] + points[:1])]
        face_edges.append(edges)
        for edge in edges:
            by_edge[edge].append(index)

    seen = set()
    for start in range(len(faces)):
        if start in seen:
            continue
        seen.add(start)
        pending = [start]
        component = []
        while pending:
            current = pending.pop()
            component.append(faces[current])
            for edge in face_edges[current]:
                for neighbor in by_edge.pop(edge, ()):
                    if neighbor not in seen:
                        seen.add(neighbor)
                        pending.append(neighbor)
        yield component


def select_edge(positions, edges, settings: Settings, clearance=None):
    if not all(len(point) == 3 and all(map(isfinite, point)) for point in positions.values()):
        raise InputError("MESH_PLACES contains invalid positions")
    xy_counts = Counter(point[:2] for point in positions.values())
    candidates = []
    for a, b in edges:
        if a not in positions or b not in positions or a == b:
            continue
        start, goal = positions[a], positions[b]
        length = dist(start[:2], goal[:2])
        if (settings.min_length <= length <= settings.max_length
                and xy_counts[start[:2]] == xy_counts[goal[:2]] == 1
                and all(abs(p[2] - settings.floor_z) <= settings.floor_tolerance for p in (start, goal))):
            candidates.append((length, min(a, b), max(a, b)))
    rejected = Counter()
    for length, a, b in sorted(set(candidates)):
        reason = clearance.check(positions[a], positions[b]) if clearance is not None else "clear"
        if reason == "clear":
            return a, b, length, dict(rejected)
        rejected[reason] += 1
    raise InputError(
        f"no eligible edge passed validation on floor z={settings.floor_z:.3f} m "
        f"({len(candidates)} candidates, rejected {dict(rejected)})"
    )


def world_for_edge(a, b, positions, settings: Settings) -> dict:
    start, goal = positions[a], positions[b]
    return {
        "schema_version": 1, "world_id": "generated_static_edge", "frame_id": "hilbert/map",
        "robot": {
            "name": "hilbert",
            "initial_pose": {
                "x": start[0], "y": start[1],
                "yaw": atan2(goal[1] - start[1], goal[0] - start[0]),
            },
            "max_linear_speed_mps": 0.5, "max_angular_speed_radps": 1.0,
            "goal_tolerance_m": 0.20, "footprint_radius_m": settings.footprint_radius,
        },
        "navigation": {
            "source": "explicit_route_graph",
            "certified_clearance_radius_m": settings.radius,
            "waypoints": {
                name: {"x": positions[node][0], "y": positions[node][1], "dsg_node": str(node)}
                for name, node in (("start", a), ("goal", b))
            },
            "edges": [["start", "goal"]],
        },
    }


def generate(path: Path, settings: Settings, mode: str):
    graph, checksum = load_snapshot(path)
    if not graph.has_layer(LAYER):
        raise InputError(f"graph has no {LAYER} layer")
    layer = graph.get_layer(LAYER)
    # The navigation PDDL domain maps symbols pN back to uppercase P node IDs.
    positions = {
        node.id.value: tuple(map(float, node.attributes.position))
        for node in layer.nodes if node.id.category == "P"
    }
    clearance = None
    if mode == "mesh":
        if not graph.has_mesh():
            raise InputError("mesh mode requires an embedded mesh in the input DSG")
        mesh = graph.mesh
        clearance = MeshClearance(mesh.get_vertices()[:3].T, mesh.get_faces().T, settings)
    a, b, length, rejected = select_edge(
        positions, ((edge.source, edge.target) for edge in layer.edges), settings, clearance
    )
    world = world_for_edge(a, b, positions, settings)
    validate_world_binding(graph, world, LAYER)
    return world, {
        "schema_version": 1, "dsg": str(path), "dsg_sha256": checksum, "mode": mode,
        "settings": asdict(settings), "length_m": length, "rejected_before_selection": rejected,
        "start": str(a), "goal": str(b),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dsg", type=Path)
    parser.add_argument("--floor-z", type=float, required=True)
    parser.add_argument("--mode", choices=("mesh", "idealized"), default="mesh")
    args = parser.parse_args()
    if not isfinite(args.floor_z):
        parser.error("floor-z must be finite")
    try:
        world, provenance = generate(args.dsg, Settings(args.floor_z), args.mode)
    except (InputError, OSError) as error:
        parser.error(str(error))
    root = OUTPUT_ROOT / "worlds"
    root.mkdir(parents=True, exist_ok=True)
    directory = Path(mkdtemp(prefix="static_edge__", dir=root))
    world_path = directory / "world.yaml"
    world_path.write_text(yaml.safe_dump(world, sort_keys=False), encoding="utf-8")
    (directory / "provenance.json").write_text(
        json.dumps(provenance, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(world_path)


if __name__ == "__main__":
    main()
