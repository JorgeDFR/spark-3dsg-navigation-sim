"""Build the planar collision map used by mesh-aware world generation."""

from math import cos, radians, sqrt

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from .graph_io import snapshot_label_names
from .scenario_schema import InputError

CELL_M = 0.05
SEARCH_STEP_M = CELL_M / 2
FLOOR_BAND_M = 0.06
EPSILON = 1e-9
MAX_CELLS = 1_500_000
CORNERS = np.array([[-1, -1], [-1, 1], [1, -1], [1, 1]]) * SEARCH_STEP_M


def label_ids(snapshot, layer_name, label):
    return {key for key, name in snapshot_label_names(snapshot, layer_name).items() if name == label}


def read_triangles(snapshot, heights):
    mesh = snapshot.get("mesh")
    if not isinstance(mesh, dict) or not mesh.get("points") or not mesh.get("faces"):
        raise InputError("mesh-aware generation requires an embedded triangle mesh; use legacy mode for a mesh-free graph")
    try:
        vertices = np.asarray(mesh["points"], dtype=float)
        faces = np.asarray(mesh["faces"])
    except (TypeError, ValueError, OverflowError) as error:
        raise InputError("invalid mesh vertices or triangle indices") from error
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not np.isfinite(vertices).all():
        raise InputError("expected finite XYZ mesh vertices")
    if faces.ndim != 2 or faces.shape[1] != 3 or faces.dtype.kind not in "iu":
        raise InputError("expected mesh faces with three integer vertex indices")
    if faces.min() < 0 or faces.max() >= len(vertices):
        raise InputError("mesh triangle index is outside the vertex array")
    floor_z = float(np.median(heights))
    labels = mesh.get("labels", [])
    floor_labels = label_ids(snapshot, "mesh", "floor")
    if floor_labels and isinstance(labels, list) and len(labels) == len(vertices):
        floor_vertices = vertices[np.isin(labels, sorted(floor_labels)) & (abs(vertices[:, 2] - floor_z) <= 0.25)]
        if len(floor_vertices):
            floor_z = float(np.median(floor_vertices[:, 2]))
    return vertices, faces, floor_z


def clip_height(polygon, z, keep_above):
    if not len(polygon):
        return polygon
    direction = 1 if keep_above else -1
    inside = direction * (polygon[:, 2] - z) >= 0
    if inside.all():
        return polygon
    result = []
    for i, current in enumerate(polygon):
        previous = polygon[i - 1]
        if inside[i - 1] != inside[i]:
            fraction = (z - previous[2]) / (current[2] - previous[2])
            result.append(previous + fraction * (current - previous))
        if inside[i]:
            result.append(current)
    return np.asarray(result)


def rasterize(polygon, origin, grid, *, centers_only=False):
    """Mark cells covered by a convex polygon, including degenerate wall projections."""
    lower = np.maximum(0, np.floor((polygon.min(axis=0) - origin) / CELL_M - EPSILON).astype(int))
    upper = np.minimum(grid.shape[::-1], np.floor((polygon.max(axis=0) - origin) / CELL_M + EPSILON).astype(int) + 1)
    left, bottom = lower
    right, top = upper
    if left >= right or bottom >= top:
        return
    if not centers_only and right - left == top - bottom == 1:
        grid[bottom, left] = True
        return
    x = origin[0] + CELL_M * (np.arange(left, right)[None, :] + 0.5)
    y = origin[1] + CELL_M * (np.arange(bottom, top)[:, None] + 0.5)
    edges = np.roll(polygon, -1, axis=0) - polygon
    if centers_only:
        cross = edges[:, 0] * (y[..., None] - polygon[:, 1]) - edges[:, 1] * (x[..., None] - polygon[:, 0])
        hits = np.all(cross >= -EPSILON, axis=-1) | np.all(cross <= EPSILON, axis=-1)
    else:
        hits = np.ones((top - bottom, right - left), dtype=bool)
        for dx, dy in edges:
            projected = -dy * polygon[:, 0] + dx * polygon[:, 1]
            centers = -dy * x + dx * y
            half = SEARCH_STEP_M * (abs(dx) + abs(dy)) + EPSILON
            hits &= (centers + half >= projected.min()) & (centers - half <= projected.max())
    grid[bottom:top, left:right] |= hits


class Cells:
    """Distance queries against closed 5 cm squares in a raster."""

    def __init__(self, mask, origin):
        self.centers = origin + (np.argwhere(mask)[:, ::-1] + 0.5) * CELL_M
        self.tree = cKDTree(self.centers)

    def distance(self, start, end, cap):
        offset = end - start
        length_squared = offset @ offset
        choices = self.tree.query_ball_point((start + end) / 2, sqrt(length_squared) / 2 + cap + sqrt(2) * SEARCH_STEP_M)
        if not choices:
            return cap
        centers = self.centers[choices]
        lower, upper = centers - SEARCH_STEP_M, centers + SEARCH_STEP_M
        if length_squared > EPSILON ** 2:
            enters, leaves = np.zeros(len(choices)), np.ones(len(choices))
            for axis in (0, 1):
                if abs(offset[axis]) <= EPSILON:
                    enters[(start[axis] < lower[:, axis]) | (start[axis] > upper[:, axis])] = np.inf
                else:
                    a = (lower[:, axis] - start[axis]) / offset[axis]
                    b = (upper[:, axis] - start[axis]) / offset[axis]
                    enters = np.maximum(enters, np.minimum(a, b))
                    leaves = np.minimum(leaves, np.maximum(a, b))
            if np.any(enters <= leaves + EPSILON):
                return 0.0
        endpoint_distances = np.linalg.norm(np.maximum(np.abs(np.array([start, end])[:, None] - centers)
                                                       - SEARCH_STEP_M, 0), axis=-1)
        result = min(cap, float(endpoint_distances.min()))
        if length_squared > EPSILON ** 2:
            corners = centers[:, None] + CORNERS
            fraction = np.clip(((corners - start) @ offset) / length_squared, 0, 1)
            result = min(result, float(np.linalg.norm(corners - (start + fraction[..., None] * offset),
                                                      axis=-1).min()))
        return result


class CollisionMap:
    def __init__(self, origin, floor_z, floor, occupied, radius):
        self.origin = origin
        self.floor_z = floor_z
        self.radius = radius
        unknown = ~floor & ~occupied
        self.occupied = Cells(occupied, origin)
        self.unknown = Cells(unknown, origin)
        self.support = floor & ~occupied
        self.occupied_mask = occupied
        self.upper = origin + CELL_M * np.asarray(floor.shape[::-1])

    @classmethod
    def from_snapshot(cls, snapshot, heights, radius):
        vertices, faces, floor_z = read_triangles(snapshot, heights)
        mesh_min, mesh_max = vertices.min(axis=0), vertices.max(axis=0)
        origin = np.floor((mesh_min[:2] - CELL_M) / CELL_M) * CELL_M
        shape = np.ceil((mesh_max[:2] + CELL_M - origin)[::-1] / CELL_M)
        if not np.isfinite(shape).all() or shape.prod() > MAX_CELLS:
            raise InputError("mesh exceeds the mesh-aware collision grid size; use legacy mode or crop the scene")
        shape = tuple(shape.astype(int))
        floor, occupied = np.zeros(shape, dtype=bool), np.zeros(shape, dtype=bool)
        triangles = vertices[faces]
        min_z, max_z = triangles[:, :, 2].min(axis=1), triangles[:, :, 2].max(axis=1)
        ground = triangles[(min_z >= floor_z - FLOOR_BAND_M) & (max_z <= floor_z + FLOOR_BAND_M)]
        normals = np.cross(ground[:, 1] - ground[:, 0], ground[:, 2] - ground[:, 0])
        nz = np.abs(normals[:, 2])
        for triangle in ground[(nz > EPSILON) & (nz >= cos(radians(20)) * np.linalg.norm(normals, axis=1))]:
            rasterize(triangle[:, :2], origin, floor, centers_only=True)
        if not floor.any():
            raise InputError("mesh-aware generation found no floor support near the waypoint elevations")
        low, high = floor_z + 0.08, floor_z + 1.0
        for index in np.flatnonzero((max_z >= low) & (min_z <= high)):
            polygon = clip_height(clip_height(triangles[index], low, True), high, False)
            if len(polygon):
                rasterize(polygon[:, :2], origin, occupied)
        return cls(origin, floor_z, floor, occupied, radius)

    def allows(self, start, end):
        # The raster's unknown cells constrain the centerline. Only mesh hits expand by the footprint.
        points = np.array([start, end])
        return (np.all(points >= self.origin) and np.all(points < self.upper)
                and self.unknown.distance(start, end, SEARCH_STEP_M) > EPSILON
                and self.occupied.distance(start, end, self.radius) + EPSILON >= self.radius)

    def fine_grid(self):
        def closed_cells(cells):
            grid = np.zeros(tuple(2 * size + 1 for size in self.support.shape), dtype=bool)
            grid[1::2, 1::2] = cells
            return ndimage.maximum_filter(grid, size=3, mode="constant")

        occupied = self.occupied_mask
        distance = (ndimage.distance_transform_edt(~closed_cells(occupied), sampling=SEARCH_STEP_M)
                    if occupied.any() else np.full(tuple(2 * size + 1 for size in occupied.shape), np.inf))
        allowed = (distance >= self.radius - EPSILON) & ~closed_cells(~self.support)
        allowed[[0, -1], :] = False
        allowed[:, [0, -1]] = False
        return allowed

    def position(self, cell):
        return self.origin + SEARCH_STEP_M * np.asarray(cell[::-1])
