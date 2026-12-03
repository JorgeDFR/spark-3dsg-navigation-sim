"""Cubic Bézier turns and multi-waypoint B-splines inside certified route corridors."""

from bisect import bisect_left, bisect_right
from functools import lru_cache
from math import atan2, dist, hypot

from .world import EPSILON

LOOKAHEAD = 0.07
TRACKING_MARGIN = 0.02


def _strengths(requested):
    return (requested * step / 10 for step in range(10, 0, -1))


def interpolate(a, b, t):
    return tuple(x + t * (y - x) for x, y in zip(a, b))


def project(point, left, right):
    delta = tuple(b - a for a, b in zip(left, right))
    length2 = sum(v * v for v in delta)
    if not length2:
        return left
    t = sum((x - a) * v for x, a, v in zip(point, left, delta)) / length2
    return interpolate(left, right, max(0.0, min(1.0, t)))


class SampledSpline:
    def __init__(self, point, derivatives, steps=32):
        self.point = point
        self.derivatives = derivatives
        self.steps = steps
        self.samples = [point(i / steps) for i in range(steps + 1)]
        self.entry, self.exit = self.samples[0], self.samples[-1]
        self.lengths = [0.0]
        for a, b in zip(self.samples, self.samples[1:]):
            self.lengths.append(self.lengths[-1] + dist(a, b))
        self.progress = 0.0
        self.parameter = 0.0

    def _parameter(self, distance):
        index = max(1, bisect_left(self.lengths, distance))
        width = self.lengths[index] - self.lengths[index - 1]
        fraction = (distance - self.lengths[index - 1]) / width if width else 0.0
        return (index - 1 + fraction) / self.steps

    def sampled_point(self, distance):
        index = max(1, bisect_left(self.lengths, distance))
        width = self.lengths[index] - self.lengths[index - 1]
        fraction = (distance - self.lengths[index - 1]) / width if width else 0.0
        return interpolate(self.samples[index - 1], self.samples[index], fraction)

    def command(self, position, limits):
        # Restrict projection to the local stretch so loops and revisited
        # waypoints cannot jump progress to a later part of the action.
        first = max(0, bisect_left(self.lengths, self.progress - EPSILON) - 1)
        stop = min(self.steps, bisect_right(self.lengths, self.progress + LOOKAHEAD))
        _, progress = min(
            (dist(position, p), self.lengths[i] + dist(self.samples[i], p))
            for i in range(first, stop)
            for p in (project(position, self.samples[i], self.samples[i + 1]),)
        )
        self.progress = max(self.progress, min(progress, self.progress + LOOKAHEAD))
        self.parameter = self._parameter(self.progress)
        t = self._parameter(min(self.lengths[-1], self.progress + LOOKAHEAD))
        (dx, dy), (ddx, ddy) = self.derivatives(t)
        curvature = abs(dx * ddy - dy * ddx) / max(hypot(dx, dy), EPSILON)**3
        # Spot can translate laterally while its yaw catches up.
        speed = min(limits.max_linear_speed_mps, max(0.08, limits.max_angular_speed_radps / max(curvature, EPSILON)))
        return self.point(t), atan2(dy, dx), speed


def _bezier_value(controls, t):
    for _ in range(len(controls) - 1):
        controls = tuple(interpolate(a, b, t) for a, b in zip(controls, controls[1:]))
    return controls[0]


def _bezier(controls):
    def derivative(points, factor):
        return tuple(tuple(factor * (y - x) for x, y in zip(a, b))
                     for a, b in zip(points, points[1:]))

    first = derivative(controls, 3)
    second = derivative(first, 2)
    return SampledSpline(lambda t: _bezier_value(controls, t),
                         lambda t: (_bezier_value(first, t), _bezier_value(second, t)))


def _hull_in_corridor(controls, edges, radius, depth=0):
    # Every cubic lies inside its control hull. Split the hull until it fits
    # inside one convex edge capsule or the subdivision budget is exhausted.
    if any(max(dist(p, project(p, *edge)) for p in controls) <= radius for edge in edges):
        return True
    if depth == 10 or any(all(dist(p, project(p, *edge)) > radius for edge in edges)
                         for p in (controls[0], controls[-1])):
        return False
    a, b, c, d = controls
    ab, bc, cd = interpolate(a, b, 0.5), interpolate(b, c, 0.5), interpolate(c, d, 0.5)
    abc, bcd = interpolate(ab, bc, 0.5), interpolate(bc, cd, 0.5)
    middle = interpolate(abc, bcd, 0.5)
    return (_hull_in_corridor((a, ab, abc, middle), edges, radius, depth + 1)
            and _hull_in_corridor((middle, bcd, cd, d), edges, radius, depth + 1))


def rounded_turn(before, corner, after, strength, clearance):
    incoming = dist(before, corner)
    outgoing = dist(corner, after)
    if min(incoming, outgoing) <= EPSILON or clearance <= TRACKING_MARGIN or not strength:
        return None
    cosine = sum((b - a) * (c - b) for a, b, c in zip(before, corner, after)) / (incoming * outgoing)
    if cosine < -0.75:
        return None
    # Adjacent turns share the midpoint on their common edge.
    entry, exit = interpolate(before, corner, 0.5), interpolate(corner, after, 0.5)
    edges = ((before, corner), (corner, after))
    for level in _strengths(strength):
        controls = (entry, interpolate(corner, entry, 0.75 * level),
                    interpolate(corner, exit, 0.75 * level), exit)
        if _hull_in_corridor(controls, edges, clearance - TRACKING_MARGIN):
            return _bezier(controls)
    return None


@lru_cache(maxsize=32)
def bspline_path(points, strength, clearance):
    if len(points) < 4 or clearance <= TRACKING_MARGIN or not strength:
        return None
    edges = tuple(zip(points, points[1:]))
    if any(dist(a, b) <= EPSILON for a, b in edges):
        return None

    import numpy as np
    from scipy.interpolate import BSpline

    count = len(points)
    breaks = np.linspace(0, 1, count - 2)
    knots = np.r_[[0.0] * 3, breaks, [1.0] * 3]
    # Fit the points at the Greville abscissae, then blend its control
    # polygon toward the original waypoint polygon in the same knot basis.
    guides = np.array([sum(knots[i + 1:i + 4]) / 3 for i in range(count)])
    basis = BSpline(knots, np.eye(count), 3)
    interpolating = np.linalg.solve(basis(guides), points)
    def span_fits(curve, first, a, b):
        left, right = curve(a), curve(b)
        span = (b - a) / 3
        controls = (left, left + span * first(a), right - span * first(b), right)
        return _hull_in_corridor(controls, edges, clearance - TRACKING_MARGIN)

    polygon = np.asarray(points)
    for level in _strengths(strength):
        curve = BSpline(knots, (1 - level) * interpolating + level * polygon, 3)
        first = curve.derivative()
        if all(span_fits(curve, first, a, b) for a, b in zip(breaks, breaks[1:])):
            break
    else:
        return None
    second = curve.derivative(2)
    path = SampledSpline(lambda t: tuple(map(float, curve(t))), lambda t: (first(t), second(t)),
                         steps=32 * (count - 3))
    return path, guides


def corridor_contains_segment(start, end, edges, radius):
    # A capsule is convex. Certify the command segment by covering it with
    # subsegments whose endpoints both belong to the same edge capsule.
    if any(max(dist(p, project(p, *edge)) for p in (start, end)) <= radius for edge in edges):
        return True
    if dist(start, end) < 0.005:
        return False
    middle = interpolate(start, end, 0.5)
    return (corridor_contains_segment(start, middle, edges, radius)
            and corridor_contains_segment(middle, end, edges, radius))
