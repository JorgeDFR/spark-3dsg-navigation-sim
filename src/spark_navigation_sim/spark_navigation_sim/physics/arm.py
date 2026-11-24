"""Arm trajectories for virtual pick and place, checked against joint feedback."""

from math import dist

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .model import ARM_JOINTS, ARM_STOW, GRIPPER

# Center of the stock gripper jaws measured in the wrist link frame.
GRASP_CENTER = np.array([0.197, 0.0, 0.007])
OPEN = -1.1
CLOSED = -0.12


class SpotArm:
    def __init__(self, robot_xml, limits):
        joints = []
        # Use the exact body-to-wrist chain, including the fixed shoulder link.
        joint_by_child = {joint.find("child").get("link"): joint for joint in robot_xml.findall("joint")}
        link = "arm_link_wr1"
        while link != "body":
            joint = joint_by_child[link]
            name = joint.get("name")
            origin = joint.find("origin")
            xyz = np.fromstring(origin.get("xyz", "0 0 0") if origin is not None else "0 0 0", sep=" ")
            rpy = np.fromstring(origin.get("rpy", "0 0 0") if origin is not None else "0 0 0", sep=" ")
            axis = joint.find("axis")
            direction = np.fromstring(axis.get("xyz"), sep=" ") if axis is not None else None
            joints.append((name, xyz, Rotation.from_euler("xyz", rpy), direction))
            link = joint.find("parent").get("link")
        self.chain = tuple(reversed(joints))
        self.lower, self.upper = map(np.array, zip(*(limits[joint] for joint in ARM_JOINTS)))

    def forward(self, values):
        xyz = np.zeros(3)
        orientation = Rotation.identity()
        angles = dict(zip(ARM_JOINTS, values))
        for name, offset, rotation, axis in self.chain:
            xyz += orientation.apply(offset)
            orientation = orientation * rotation
            if name in angles:
                orientation = orientation * Rotation.from_rotvec(axis * angles[name])
        return xyz + orientation.apply(GRASP_CENTER), orientation

    def solve(self, target, current):
        start = np.clip(current, self.lower, self.upper)

        def residual(values):
            pos, orientation = self.forward(values)
            direction = orientation.apply([1.0, 0.0, 0.0])
            return np.r_[pos - target, (direction - [0, 0, -1]) * 0.06, (values - start) * 0.008]

        result = least_squares(residual, start, bounds=(self.lower, self.upper), max_nfev=100)
        if dist(self.forward(result.x)[0], target) > 0.045:
            return None
        return dict(zip(ARM_JOINTS, result.x))


class Manipulation:
    def __init__(self, controller, action):
        self.controller = controller
        self.target = np.asarray(controller.sim.gazebo_target(action.target))
        self.pick = action.kind == "PICK"
        self.stage = "approach"

    def advance(self):
        driver = self.controller
        jaw = OPEN if self.pick else CLOSED
        if self.stage == "approach":
            if not self.move(self.target + [0, 0, 0.075], jaw):
                return "FAILED", "gazebo_arm_target_unreachable"
            self.stage = "descend"
            return None, ""
        if not driver.arm_at_target():
            return None, ""
        if self.stage == "descend":
            if not self.move(self.target, jaw):
                return "FAILED", "gazebo_arm_target_unreachable"
            self.stage = "at_target"
        elif self.stage == "at_target":
            if dist(driver.grasp_point(), self.target) > 0.08:
                return "FAILED", "gazebo_arm_missed_target"
            driver.arm_targets[GRIPPER] = CLOSED if self.pick else OPEN
            self.stage = "gripper"
        elif self.stage == "gripper":
            if not self.move(self.target + [0, 0, 0.13], driver.arm_targets[GRIPPER]):
                return "FAILED", "gazebo_arm_lift_unreachable"
            self.stage = "retract"
        elif self.stage == "retract":
            if self.pick:
                return "SUCCESS", "object_picked"
            driver.arm_targets = dict(ARM_STOW)
            self.stage = "stow"
        elif self.stage == "stow":
            return "SUCCESS", "object_placed"
        return None, ""

    def move(self, point, jaw):
        driver = self.controller
        local = driver.body_rotation.inv().apply(point - driver.body_position)
        solution = driver.arm.solve(local, [driver.positions[joint] for joint in ARM_JOINTS])
        if solution is None:
            return False
        driver.arm_targets = {**solution, GRIPPER: jaw}
        return True
