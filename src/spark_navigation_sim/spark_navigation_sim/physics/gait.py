"""Low-speed crawl targets for the pinned Spot leg geometry."""

from math import acos, atan2, cos, hypot, pi, sin, sqrt

from ..domain.motion import normalize

LEG_ORDER = ("front_left", "rear_right", "front_right", "rear_left")
LEG_SUFFIXES = ("hip_x", "hip_y", "knee")
HIP_X = 0.29785
HIP_Y = 0.055
HIP_OFFSET = 0.110945
UPPER_X = 0.025
UPPER_Z = 0.3205
LOWER_LENGTH = 0.3365
BODY_HEIGHT = 0.53
FOOT_RADIUS = 0.036
PERIOD = 1.6
STANCE = 0.76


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


def leg_targets(phase, forward=0.0, lateral=0.0, turn=0.0, roll=0.0, pitch=0.0):
    moving = any((forward, lateral, turn))
    swing_leg = None
    for index, name in enumerate(LEG_ORDER):
        leg_phase = (phase + index / 4) % 1
        if leg_phase > STANCE:
            swing_leg = name, sin(pi * (leg_phase - STANCE) / (1 - STANCE))
            break
    shift_x = shift_y = 0.0
    if moving and swing_leg:
        name, swing_height = swing_leg
        shift_x = (0.045 if name.startswith("front") else -0.045) * swing_height
        shift_y = (0.06 if name.endswith("left") else -0.06) * swing_height

    targets = {}
    for index, name in enumerate(LEG_ORDER):
        side = 1 if name.endswith("left") else -1
        hip_x = HIP_X if name.startswith("front") else -HIP_X
        foot_y = side * (HIP_Y + HIP_OFFSET + 0.035)
        leg_phase = (phase + index / 4) % 1
        lift = 0.0
        if leg_phase < STANCE:
            stride = 0.5 - leg_phase / STANCE
        else:
            swing = (leg_phase - STANCE) / (1 - STANCE)
            stride = -0.5 * cos(pi * swing)
            if moving:
                lift = 0.055 * sin(pi * swing) ** 2
        x = (forward - turn * foot_y) * PERIOD * STANCE * stride + shift_x
        y = foot_y - side * HIP_Y + (lateral + turn * hip_x) * PERIOD * STANCE * stride + shift_y
        z = FOOT_RADIUS - BODY_HEIGHT + lift - foot_y * roll * 0.4 + hip_x * pitch * 0.4
        angles = leg_angles(x, y, z, side)
        targets.update((f"{name}_{suffix}", angle) for suffix, angle in zip(LEG_SUFFIXES, angles))
    return targets
