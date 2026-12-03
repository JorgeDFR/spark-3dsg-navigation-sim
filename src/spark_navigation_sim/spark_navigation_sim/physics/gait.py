"""CHAMP foot trajectories and inverse kinematics for the pinned Spot."""

from math import acos, atan2, cos, hypot, sin, sqrt

from ..domain.motion import normalize
from .limits import load_physics_limits

LEG_ORDER = ("front_left", "front_right", "rear_left", "rear_right")
LEG_SUFFIXES = ("hip_x", "hip_y", "knee")
HIP_X = 0.29785
HIP_Y = 0.055
HIP_OFFSET = 0.110945
UPPER_X = 0.025
UPPER_Z = 0.3205
LOWER_LENGTH = 0.3365
BODY_HEIGHT = 0.53
FOOT_RADIUS = 0.036



def leg_angles(x, y, z, side):
    hip_offset = side * HIP_OFFSET
    planar_z = -sqrt(max(0.0, y * y + z * z - hip_offset * hip_offset))
    roll = normalize(atan2(z, y) - atan2(planar_z, hip_offset))
    upper_length = hypot(UPPER_X, UPPER_Z)
    cosine = (x * x + planar_z * planar_z - upper_length**2 - LOWER_LENGTH**2) / (
        2 * upper_length * LOWER_LENGTH
    )
    bend = -acos(max(-1.0, min(1.0, cosine)))
    upper = atan2(-x, -planar_z) - atan2(
        LOWER_LENGTH * sin(bend), upper_length + LOWER_LENGTH * cos(bend)
    )
    upper_offset = -atan2(UPPER_X, UPPER_Z)
    return roll, upper - upper_offset, bend + upper_offset


def nominal_foot(name):
    side = 1 if name.endswith("left") else -1
    x = HIP_X if name.startswith("front") else -HIP_X
    return x, side * (HIP_Y + HIP_OFFSET + 0.035), FOOT_RADIUS - BODY_HEIGHT


def spot_targets(offsets, roll=0.0, pitch=0.0):
    targets = {}
    for name, (dx, dy, dz) in zip(LEG_ORDER, offsets, strict=True):
        x, y, z = nominal_foot(name)
        side = 1 if name.endswith("left") else -1
        angles = leg_angles(dx, y - side * HIP_Y + dy,
                            z + dz - y * roll * 0.4 + x * pitch * 0.4, side)
        targets.update((f"{name}_{suffix}", angle) for suffix, angle in zip(LEG_SUFFIXES, angles))
    return targets


def standing_targets():
    return spot_targets(((0.0, 0.0, 0.0),) * len(LEG_ORDER))


class ChampGait:
    """CHAMP foot targets with the existing Spot-specific inverse kinematics."""

    def __init__(self, limits=None):
        from spark_champ import LegTrajectory

        limits = limits or load_physics_limits()
        self.trajectory = LegTrajectory([nominal_foot(name) for name in LEG_ORDER],
                                        limits.max_linear_speed_mps, limits.max_angular_speed_radps)

    def targets(self, dt, forward=0.0, lateral=0.0, turn=0.0, roll=0.0, pitch=0.0, *, crouch=0.0):
        offsets = self.trajectory.offsets(forward, lateral, turn, dt)
        # Taper foot lift to zero as the velocity filter brings the robot to rest.
        lift_scale = min(1.0, max(hypot(forward, lateral), abs(turn) * HIP_X) / 0.035)
        offsets = [(x, y, z * lift_scale) for x, y, z in offsets]
        if crouch:
            posture = self.trajectory.posture_offsets(crouch)
            offsets = [tuple(a + b for a, b in zip(step, pose)) for step, pose in zip(offsets, posture)]
        return spot_targets(offsets, roll, pitch)
