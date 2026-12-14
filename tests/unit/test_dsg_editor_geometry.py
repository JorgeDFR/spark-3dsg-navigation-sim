from math import pi

import numpy as np
import pytest

from visualization.spark_dsg_editor.geometry import Box, MIN_SIZE


@pytest.mark.parametrize("axis,sign", [(0, 1), (1, -1), (2, 1)])
def test_resize_uses_the_local_axis_and_keeps_the_opposite_face_fixed(axis, sign):
    box = Box((7, 4, 1), (2, 3, 4)).rotate(pi / 3)
    normal = sign * box.rotation.as_matrix()[:, axis]
    original_handle = box.face_handle(axis, sign)
    target = original_handle + normal * 0.4 + box.rotation.as_matrix()[:, (axis + 1) % 3]
    resized = box.resize(axis, sign, target)

    assert resized.size[axis] == pytest.approx(box.size[axis] + 0.4)
    assert resized.face_handle(axis, -sign) == pytest.approx(box.face_handle(axis, -sign))
    assert resized.face_handle(axis, sign) == pytest.approx(original_handle + normal * 0.4)
    assert resized.orientation == box.orientation


def test_resize_cannot_invert_a_box():
    box = Box((0, 0, 0), (1, 1, 1))
    resized = box.resize(0, -1, (10, 0, 0))
    assert resized.size == pytest.approx((MIN_SIZE, 1, 1))
    assert resized.face_handle(0, 1) == pytest.approx(box.face_handle(0, 1))


def test_wireframe_matches_a_moved_and_rotated_box():
    box = Box((0, 0, 0), (1.0, 0.10, 2.0)).rotate(pi / 2).move((5, 6, 1))
    points = np.array(list(box.outline()))
    assert len(points) == 24
    assert tuple(points.min(axis=0)) == pytest.approx((4.95, 5.5, 0))
    assert tuple(points.max(axis=0)) == pytest.approx((5.05, 6.5, 2))
