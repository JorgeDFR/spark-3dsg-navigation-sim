"""Box geometry shared by the graph document and RViz drag controls."""

from dataclasses import dataclass, replace
from itertools import product
from math import isfinite

import numpy as np
from scipy.spatial.transform import Rotation

IDENTITY = (0.0, 0.0, 0.0, 1.0)
MIN_SIZE = 0.02


@dataclass(frozen=True)
class Box:
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    orientation: tuple[float, float, float, float] = IDENTITY

    @property
    def rotation(self):
        return Rotation.from_quat(self.orientation)

    def face_handle(self, axis, sign):
        radius = self.size[axis] / 2 + 0.08
        return tuple(self.center + sign * radius * self.rotation.as_matrix()[:, axis])

    def resize(self, axis, sign, handle_position):
        """Move one face along its normal, leaving the opposite face fixed."""
        direction = sign * self.rotation.as_matrix()[:, axis]
        offset = np.dot(np.subtract(handle_position, self.face_handle(axis, sign)), direction)
        if abs(offset) < 1e-6:
            return self
        change = max(offset, min(MIN_SIZE, self.size[axis]) - self.size[axis])
        size = list(self.size)
        size[axis] += change
        return replace(self, center=tuple(self.center + change / 2 * direction), size=tuple(size))

    def move(self, center):
        return self if np.allclose(center, self.center, atol=1e-6, rtol=0) else replace(self, center=center)

    def rotate(self, yaw):
        if abs(yaw) < 1e-6:
            return self
        orientation = Rotation.from_rotvec((0.0, 0.0, yaw)) * self.rotation
        return replace(self, orientation=tuple(orientation.as_quat()))

    def outline(self):
        """Return pairs of corners for RViz's LINE_LIST marker."""
        signs = np.array(list(product((-1, 1), repeat=3)))
        corners = self.center + self.rotation.apply(signs * self.size / 2)
        for i in range(len(corners)):
            for stride in (4, 2, 1):
                if not i & stride:
                    yield corners[i]
                    yield corners[i + stride]

    def valid(self):
        return (
            all(isfinite(x) and abs(x) <= np.finfo(np.float32).max for x in self.center)
            and all(isfinite(x) and 0 < x <= np.finfo(np.float32).max for x in self.size)
            and all(map(isfinite, self.orientation))
            and np.linalg.norm(self.orientation) > 0
        )
