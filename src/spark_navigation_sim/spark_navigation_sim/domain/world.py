"""Explicit, planar centerlines with authored footprint clearance."""

from dataclasses import dataclass, field
from math import dist

XY = tuple[float, float]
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


@dataclass
class World:
    frame: str
    robot: Robot
    waypoints: dict[str, XY]
    edges: tuple[Edge, ...]
    blocked: set[Edge] = field(default_factory=set)

    def adjacent_segment(self, start: XY, goal: XY) -> Edge | None:
        for a, b in self.edges:
            left, right = self.waypoints[a], self.waypoints[b]
            if on_segment(start, left, right) and on_segment(goal, left, right):
                return a, b
        return None

    def apply(self, event: Event) -> dict:
        old = event.edge in self.blocked
        blocked = event.kind == "block_edge"
        if blocked:
            self.blocked.add(event.edge)
        else:
            self.blocked.discard(event.edge)
        return {"tick": event.tick, "type": event.kind, "edge": event.edge,
                "old": old, "new": blocked}
