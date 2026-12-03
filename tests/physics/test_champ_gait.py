"""Check the installed CHAMP adapter before comparing measured Spot missions."""

from math import isfinite

import pytest

from spark_navigation_sim.physics.gait import LEG_ORDER, ChampGait, spot_targets, standing_targets
from spark_navigation_sim.physics.limits import PhysicsLimits

pytestmark = pytest.mark.physics


@pytest.mark.parametrize("command", [
    (0.13, 0.0, 0.0),
    (-0.13, 0.0, 0.0),
    (0.0, 0.10, 0.0),
    (0.0, 0.0, 0.30),
    (0.07, -0.07, 0.20),
])
def test_champ_returns_spot_to_stand(command):
    gait = ChampGait()
    stand = standing_targets()
    assert gait.targets(0.02) == pytest.approx(stand)
    samples = [gait.targets(0.02, *command) for _ in range(75)]
    joint_poses = [[sample[name] for sample in samples] for name in stand]
    assert all(isfinite(angle) for poses in joint_poses for angle in poses)
    assert sum(max(poses) - min(poses) > 0.01 for poses in joint_poses) >= 4
    assert gait.targets(0.02) == pytest.approx(stand)
    assert gait.targets(0.02, roll=0.1, pitch=-0.1) == pytest.approx(
        spot_targets([(0.0, 0.0, 0.0)] * len(LEG_ORDER), roll=0.1, pitch=-0.1)
    )


def test_champ_body_controller_crouches_without_repositioning_feet():
    gait = ChampGait()
    for offset in gait.trajectory.posture_offsets(0.08):
        assert offset == pytest.approx((0.0, 0.0, 0.08), abs=1e-6)
    stand = standing_targets()
    crouched = gait.targets(0.02, crouch=0.08)
    assert all(crouched[f"{leg}_knee"] < stand[f"{leg}_knee"] for leg in LEG_ORDER)
    assert gait.targets(0.02) == pytest.approx(stand)


def test_champ_uses_configured_linear_and_yaw_caps():
    limits = PhysicsLimits(0.25, 0.55)
    upper, capped = ChampGait(limits), ChampGait(limits)
    slower = ChampGait(PhysicsLimits(0.13, 0.30))
    different_from_slower = False
    for _ in range(75):
        target = capped.targets(0.02, 0.25, 0.0, 0.55)
        assert upper.targets(0.02, 0.40, 0.0, 0.85) == pytest.approx(target)
        different_from_slower |= slower.targets(0.02, 0.25, 0.0, 0.55) != pytest.approx(target)
    assert different_from_slower
