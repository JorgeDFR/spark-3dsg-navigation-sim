"""Planar traversal graphs with optional waypoint elevations."""

from dataclasses import asdict, dataclass, field
from math import dist

XY = tuple[float, float]
XYZ = tuple[float, float, float]
Edge = tuple[str, str]
EPSILON = 1e-7


def edge_key(a: str, b: str) -> Edge:
    return min(a, b), max(a, b)


def on_segment(point: XY, start: XY, end: XY) -> bool:
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = dist(start, end)
    px, py = point[0] - start[0], point[1] - start[1]
    projection = (dx * px + dy * py) / length
    return (
        -EPSILON <= projection <= length + EPSILON
        and abs(dx * py - dy * px) / length <= EPSILON
    )


def cross(p: XY, q: XY, r: XY) -> float:
    return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])


def interior_crossing(a: XY, b: XY, c: XY, d: XY) -> bool:
    ab_sides = cross(a, b, c), cross(a, b, d)
    cd_sides = cross(c, d, a), cross(c, d, b)
    return min(ab_sides) < 0 < max(ab_sides) and min(cd_sides) < 0 < max(cd_sides)


@dataclass(frozen=True)
class Robot:
    name: str
    initial: XY
    yaw: float
    linear_speed: float
    angular_speed: float
    tolerance: float
    radius: float


@dataclass(frozen=True)
class Event:
    tick: int
    kind: str
    edge: Edge


@dataclass(frozen=True)
class Obstacle:
    center: XYZ
    size: XYZ
    expansion_m: float = 0.0

    def intersects(self, start: XYZ, end: XYZ, radius: float) -> bool:
        """Clip the segment to the box, expanded horizontally for robot clearance."""
        enter, leave = 0.0, 1.0
        for origin, target, center, size, padding in zip(
            start, end, self.center, self.size, (radius + self.expansion_m,) * 2 + (0.0,),
        ):
            half = size / 2 + padding + EPSILON
            low, high = center - half, center + half
            delta = target - origin
            if delta == 0.0:
                if not low <= origin <= high:
                    return False
                continue
            first, last = sorted(((low - origin) / delta, (high - origin) / delta))
            enter, leave = max(enter, first), min(leave, last)
            if enter > leave:
                return False
        return True


@dataclass(frozen=True)
class ObstacleEvent:
    tick: int
    kind: str
    obstacle_id: str
    obstacle: Obstacle | None = None


@dataclass
class World:
    frame: str
    robot: Robot
    waypoints: dict[str, XY]
    edges: tuple[Edge, ...]
    closed_edges: set[Edge] = field(default_factory=set)
    objects: dict[str, XYZ] = field(default_factory=dict)
    elevations: dict[str, float] = field(default_factory=dict)
    obstacles: dict[str, Obstacle] = field(default_factory=dict)
    blocked: set[Edge] = field(init=False)
    _obstacle_edges: dict[str, set[Edge]] = field(init=False, repr=False)
    _names_by_xy: dict[XY, str] = field(init=False, repr=False)
    _incident: dict[str, set[Edge]] = field(init=False, repr=False)

    def __post_init__(self):
        self._names_by_xy = {point: name for name, point in self.waypoints.items()}
        self._incident = {name: set() for name in self.waypoints}
        for edge in self.edges:
            for name in edge:
                self._incident[name].add(edge)
        self._obstacle_edges = {name: self.obstacle_edges(box) for name, box in self.obstacles.items()}
        self._update_blocked()

    def adjacent_segment(self, start: XY, goal: XY) -> Edge | None:
        start_name, goal_name = self._names_by_xy.get(start), self._names_by_xy.get(goal)
        if start_name is not None and goal_name is not None and start_name != goal_name:
            edge = edge_key(start_name, goal_name)
            return edge if edge in self._incident[start_name] else None
        name = start_name if start_name is not None else goal_name
        candidates = self.edges if name is None else sorted(self._incident[name])
        for a, b in candidates:
            left, right = self.waypoints[a], self.waypoints[b]
            if on_segment(start, left, right) and on_segment(goal, left, right):
                return a, b
        return None

    def elevation(self, point: XY, edge: Edge | None = None) -> float:
        if not self.elevations:
            return 0.0
        if edge is None:
            name = self._names_by_xy.get(point)
            if name is not None:
                return self.elevations.get(name, 0.0)
            edge = self.adjacent_segment(point, point)
            if edge is None:
                return 0.0
        a, b = edge
        fraction = dist(self.waypoints[a], point) / dist(self.waypoints[a], self.waypoints[b])
        left, right = self.elevations.get(a, 0.0), self.elevations.get(b, 0.0)
        return left + fraction * (right - left)

    def obstacle_edges(self, obstacle: Obstacle) -> set[Edge]:
        positions = {
            name: (*xy, self.elevations.get(name, 0.0)) for name, xy in self.waypoints.items()
        }
        return {edge for edge in self.edges
                if obstacle.intersects(positions[edge[0]], positions[edge[1]], self.robot.radius)}

    def _update_blocked(self) -> None:
        self.blocked = self.closed_edges.union(*self._obstacle_edges.values())

    def apply(self, event: Event | ObstacleEvent) -> dict:
        previous = self.blocked
        if isinstance(event, Event):
            if event.kind == "block_edge":
                self.closed_edges.add(event.edge)
            else:
                self.closed_edges.discard(event.edge)
            self._update_blocked()
            return {"tick": event.tick, "type": event.kind, "edge": event.edge,
                    "old": event.edge in previous, "new": event.edge in self.blocked}

        name = event.obstacle_id
        if event.obstacle is not None:
            obstacle = self.obstacles[name] = event.obstacle
            affected = self._obstacle_edges[name] = self.obstacle_edges(obstacle)
        else:
            obstacle = self.obstacles.pop(name)
            affected = self._obstacle_edges.pop(name)
        self._update_blocked()
        return {"tick": event.tick, "type": event.kind, "obstacle_id": name,
                "box": asdict(obstacle), "affected_edges": sorted(affected),
                "blocked_edges": sorted(self.blocked - previous),
                "reopened_edges": sorted(previous - self.blocked)}
