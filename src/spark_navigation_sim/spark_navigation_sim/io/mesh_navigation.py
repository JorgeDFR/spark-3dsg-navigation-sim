"""Filter the source route graph and reconnect interrupted passages."""

from collections import Counter, defaultdict
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import product
from math import hypot, sqrt

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from ..domain.world import edge_key
from .mesh_collision import EPSILON, FLOOR_BAND_M, SEARCH_STEP_M, CollisionMap, label_ids
from .scenario_schema import InputError

CORE_DEPTHS_M = (0.17, 0.27, 0.39)
NEIGHBORS = ((0, 1), (1, 0), (0, -1), (-1, 0), (-1, -1), (-1, 1), (1, -1), (1, 1))


@dataclass
class Passage:
    center: np.ndarray
    left: list[str]
    right: list[str]
    width: float
    depth: float
    door: bool
    room_transition: bool


def layer_nodes(snapshot, name):
    key = snapshot["layer_names"].get(name)
    if not key:
        return {}
    return {node["id"]: node["attributes"] for node in snapshot["nodes"]
            if (node["layer"], node.get("partition", 0)) == (key["layer"], key["partition"])}


def spatial_seeds(snapshot):
    door_labels = label_ids(snapshot, "OBJECTS", "door")
    doors = [np.asarray(attrs["position"][:2]) for attrs in layer_nodes(snapshot, "OBJECTS").values()
             if attrs.get("type") == "ObjectNodeAttributes" and attrs.get("semantic_label") in door_labels]
    places, rooms = layer_nodes(snapshot, "PLACES"), layer_nodes(snapshot, "ROOMS")
    room_places = []
    for edge in snapshot["edges"]:
        child, parent = edge["source"], edge["target"]
        if child in rooms:
            child, parent = parent, child
        if child in places and parent in rooms:
            room_places.append((parent, places[child]["position"][:2]))
    return doors, room_places


def locally_connected(adjacency, left, right, center, positions, limit=2.5):
    goal = set(right)
    seen, pending = set(left), list(left)
    while pending:
        node = pending.pop()
        if node in goal:
            return True
        for other in adjacency[node]:
            if other not in seen and np.linalg.norm(positions[other] - center) <= limit:
                pending.append(other)
                seen.add(other)
    return False


def route_side(adjacency, names, center, positions):
    """Require an existing local route on either side of an opening."""
    nearby = {name for name in names if np.linalg.norm(positions[name] - center) <= 2.3}
    groups = []
    while nearby:
        start = min(nearby)
        nearby.remove(start)
        group, pending = [start], [start]
        while pending:
            for other in sorted(adjacency[pending.pop()] & nearby):
                group.append(other)
                pending.append(other)
                nearby.remove(other)
        if len(group) >= 3 and any(np.linalg.norm(positions[name] - positions[start]) >= 0.4 for name in group):
            groups.append(group)
    return max(groups, key=lambda group: (len(group), -min(np.linalg.norm(positions[n] - center) for n in group)),
               default=[])


def find_path(grid, depth, start, goal, limit):
    """Search a local fine raster. Continuous swept checks are applied to the result."""
    lower = np.maximum(0, np.minimum(start, goal) - round(0.65 / SEARCH_STEP_M))
    upper = np.minimum(grid.shape, np.maximum(start, goal) + round(0.65 / SEARCH_STEP_M) + 1)
    pending = [(hypot(goal[0] - start[0], goal[1] - start[1]), 0.0, start)]
    costs, previous = {start: 0.0}, {}
    while pending:
        _, cost, cell = heappop(pending)
        if cost > costs[cell] + EPSILON:
            continue
        if cell == goal:
            path = [cell]
            while cell in previous:
                cell = previous[cell]
                path.append(cell)
            return list(reversed(path))
        row, col = cell
        for dy, dx in NEIGHBORS:
            y, x = row + dy, col + dx
            if not (lower[0] <= y < upper[0] and lower[1] <= x < upper[1] and grid[y, x]):
                continue
            if dy and dx and not (grid[y, col] and grid[row, x]):
                continue
            # Favor the middle of a passage. The exact mesh radius is checked separately.
            closeness = max(0.0, (0.15 - depth[y, x]) / 0.15)
            estimate = cost + (sqrt(2) if dx and dy else 1) * (1 + 0.18 * closeness ** 2)
            remaining = hypot(goal[0] - y, goal[1] - x)
            if (estimate + remaining) * SEARCH_STEP_M <= limit and estimate < costs.get((y, x), np.inf):
                costs[y, x] = estimate
                previous[y, x] = cell
                heappush(pending, (estimate + remaining, estimate, (y, x)))
    return []


def passes_opening(route, center, tolerance):
    for start, end in zip(route, route[1:]):
        offset = end - start
        t = np.clip(((center - start) @ offset) / (offset @ offset), 0, 1)
        if np.linalg.norm(center - (start + t * offset)) <= tolerance:
            return True
    return False


class PassageRepair:
    def __init__(self, collision, positions, edges, snapshot):
        self.map = collision
        self.positions = positions
        self.adjacency = defaultdict(set)
        self.edges = set()
        for a, b in edges:
            self.connect(a, b)
        self.grid = collision.fine_grid()
        self.depth = ndimage.distance_transform_edt(self.grid, sampling=SEARCH_STEP_M)
        self.zones = ndimage.label(self.grid)[0]
        self.anchors = {name: cell for name in sorted(self.adjacency)
                        if (cell := self.anchor(positions[name])) is not None}
        self.doors, room_places = spatial_seeds(snapshot)
        self.room_ids = [room for room, _ in room_places]
        self.room_tree = cKDTree(np.asarray([xy for _, xy in room_places])) if room_places else None

    def connect(self, a, b):
        self.edges.add(edge_key(a, b))
        self.adjacency[a].add(b)
        self.adjacency[b].add(a)

    def anchor(self, position):
        row, col = np.rint((position - self.map.origin)[::-1] / SEARCH_STEP_M).astype(int)
        cells = [(y, x) for y in range(max(0, row - 3), min(self.grid.shape[0], row + 4))
                 for x in range(max(0, col - 3), min(self.grid.shape[1], col + 4)) if self.grid[y, x]]
        cells.sort(key=lambda cell: (np.linalg.norm(self.map.position(cell) - position), -self.depth[cell]))
        return next((cell for cell in cells if self.map.allows(position, self.map.position(cell))), None)

    def room(self, names):
        if self.room_tree is None:
            return None
        distances, indices = self.room_tree.query([self.positions[name] for name in names], k=7,
                                                 distance_upper_bound=1.8)
        votes = Counter()
        for distance, index in zip(distances.flat, indices.flat, strict=True):
            if index < len(self.room_ids):
                votes[self.room_ids[index]] += 1 / (0.15 + distance) ** 2
        ranked = votes.most_common(2)
        return ranked[0][0] if ranked and (len(ranked) == 1 or ranked[0][1] >= 1.6 * ranked[1][1]) else None

    def passage(self, center, left, right, width, depth):
        left = route_side(self.adjacency, left, center, self.positions)
        right = route_side(self.adjacency, right, center, self.positions)
        if not left or not right or locally_connected(self.adjacency, left, right, center, self.positions):
            return None
        left_room, right_room = self.room(left), self.room(right)
        door = any(np.linalg.norm(center - pos) < 0.9 for pos in self.doors)
        return Passage(center, left, right, width, depth, door,
                       bool(door or (left_room and right_room and left_room != right_room)))

    def geometric_passages(self):
        for depth in CORE_DEPTHS_M:
            cores, count = ndimage.label(self.depth >= depth)
            counts = np.bincount([cores[cell] for cell in self.anchors.values()], minlength=count + 1)
            areas = np.bincount(cores.ravel(), minlength=count + 1) * SEARCH_STEP_M ** 2
            keep = (counts >= 2) & (areas >= 0.65)
            keep[0] = False
            if np.count_nonzero(keep) < 2:
                continue
            cores *= keep[cores]
            indices = ndimage.distance_transform_edt(cores == 0, return_distances=False, return_indices=True)
            basins = cores[tuple(indices)]
            members = defaultdict(list)
            for name, cell in self.anchors.items():
                members[basins[cell]].append(name)
            for (a, b), cells in self.frontiers(basins).items():
                rows, cols = np.asarray(cells).T
                y0, x0, y1, x1 = rows.min(), cols.min(), rows.max(), cols.max()
                frontier = np.zeros((y1 - y0 + 1, x1 - x0 + 1), dtype=bool)
                frontier[rows - y0, cols - x0] = True
                labels, size = ndimage.label(ndimage.maximum_filter(frontier, size=3), structure=np.ones((3, 3)))
                groups = labels[rows - y0, cols - x0]
                for group in range(1, size + 1):
                    ys, xs = rows[groups == group], cols[groups == group]
                    if len(ys) < 2:
                        continue
                    width = float(max(np.ptp(xs), np.ptp(ys))) * SEARCH_STEP_M
                    depths = self.depth[ys, xs]
                    index = np.argmin(np.abs(depths - np.percentile(depths, 75)))
                    if width <= 1.45 and depths[index] <= 0.34:
                        center = self.map.position((ys[index], xs[index]))
                        gate = self.passage(center, members[a], members[b], width, float(depths[index]))
                        if gate:
                            yield gate

    def frontiers(self, basins):
        frontiers = defaultdict(set)
        ny, nx = basins.shape
        for dy, dx in ((1, 0), (0, 1)):
            a, b = basins[:ny-dy, :nx-dx], basins[dy:, dx:]
            for y, x in np.argwhere((a != b) & self.grid[:ny-dy, :nx-dx] & self.grid[dy:, dx:]):
                frontiers[tuple(sorted((a[y, x], b[y, x])))].add((int(y), int(x)))
        return {key: sorted(cells) for key, cells in sorted(frontiers.items())}

    def door_passages(self):
        for center in self.doors:
            cells = self.map.occupied.tree.query_ball_point(center, 0.98)
            relative = self.map.occupied.centers[cells] - center
            relative = relative[np.linalg.norm(relative, axis=1) > 0.38]
            if len(relative) < 8:
                continue
            normal = np.linalg.eigh(relative.T @ relative)[1][:, 0]
            left, right = [], []
            for name in self.anchors:
                offset = self.positions[name] - center
                side = offset @ normal
                if np.linalg.norm(offset) <= 2.3 and abs(side) > 0.12:
                    (left if side > 0 else right).append(name)
            gate = self.passage(center, left, right, 1.0, 0.29)
            if gate:
                yield gate

    def route(self, a, b):
        start, end = self.positions[a], self.positions[b]
        if self.map.allows(start, end):
            return [start, end]
        distance = np.linalg.norm(start - end)
        cells = find_path(self.grid, self.depth, self.anchors[a], self.anchors[b], max(1.7, 1.9 * distance + 0.6))
        if not cells:
            return []
        points = [start]
        for cell in cells:
            position = self.map.position(cell)
            if np.linalg.norm(position - points[-1]) > EPSILON and np.linalg.norm(position - end) > EPSILON:
                points.append(position)
        points.append(end)
        path, current = [start], 0
        while current < len(points) - 1:
            next_index = next((i for i in range(len(points) - 1, current, -1)
                               if self.map.allows(points[current], points[i])), None)
            if next_index is None:
                return []
            current = next_index
            path.append(points[current])
        return path

    def connector(self, gate):
        if locally_connected(self.adjacency, gate.left, gate.right, gate.center, self.positions):
            return None
        pairs = []
        for a, b in product(gate.left, gate.right):
            if self.zones[self.anchors[a]] != self.zones[self.anchors[b]]:
                continue
            start, end = self.positions[a], self.positions[b]
            length = np.linalg.norm(start - end)
            if 0.25 <= length <= 3.35:
                approach = np.linalg.norm(start - gate.center) + np.linalg.norm(end - gate.center)
                pairs.append((length + 0.28 * approach, a, b))
        viable = []
        for _, a, b in sorted(pairs)[:14]:
            path = self.route(a, b)
            if path and passes_opening(path, gate.center, max(0.43, gate.width * 0.7)):
                length = sum(np.linalg.norm(v - u) for u, v in zip(path, path[1:]))
                if length <= 4.1:
                    viable.append((len(path), length, a, b, path))
        return min(viable, key=lambda row: row[:4], default=None)


def mesh_navigation(snapshot, navigation, radius):
    waypoints = navigation["waypoints"]
    positions = {name: np.array([values["x"], values["y"]]) for name, values in waypoints.items()}
    collision = CollisionMap.from_snapshot(snapshot, [point["z"] for point in waypoints.values()], radius)
    on_floor = {name for name, point in waypoints.items() if abs(point["z"] - collision.floor_z) <= FLOOR_BAND_M}
    edges = [edge_key(a, b) for a, b in navigation["edges"]
             if a in on_floor and b in on_floor and collision.allows(positions[a], positions[b])]
    if not edges:
        raise InputError("mesh-aware generation found no clear edges; check the floor and footprint or use legacy mode")
    repair = PassageRepair(collision, positions, edges, snapshot)
    gates = sorted([*repair.geometric_passages(), *repair.door_passages()],
                   key=lambda g: (not g.room_transition, not g.door, g.depth, g.width))
    index_mask = (1 << 56) - 1
    # Allocate beyond both P and p symbols because the planner lowercases them.
    next_index = 1 + max((node["id"] & index_mask for node in snapshot["nodes"]
                          if node["id"] >> 56 in (ord("P"), ord("p"))), default=-1)
    names = {tuple(positions[name]): name for name in sorted(on_floor)}
    centers = []
    for gate in gates:
        if any(np.linalg.norm(center - gate.center) < 0.95 for center in centers):
            continue
        result = repair.connector(gate)
        if not result:
            continue
        _, _, a, b, path = result
        previous = a
        for position in path[1:-1]:
            xy = tuple(position)
            name = names.get(xy)
            if name is None:
                if next_index > index_mask:
                    raise InputError("no unused symbols for repaired MeshPlaces")
                name = f"P{next_index}"
                waypoints[name] = {"x": float(position[0]), "y": float(position[1]), "z": collision.floor_z,
                                   "dsg_node": str((ord("P") << 56) + next_index)}
                names[xy], positions[name] = name, position
                next_index += 1
            if previous != name:
                repair.connect(previous, name)
            previous = name
        if previous != b:
            repair.connect(previous, b)
        centers.append(gate.center)
    active = {name for edge in repair.edges for name in edge}
    return {name: point for name, point in waypoints.items() if name in active}, sorted(repair.edges)
