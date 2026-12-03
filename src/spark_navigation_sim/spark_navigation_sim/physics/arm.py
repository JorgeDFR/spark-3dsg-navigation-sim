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
# Allow room for the downward-facing jaws to open and close above the floor.
MIN_GRASP_HEIGHT = 0.075
STAGE_TIMEOUT_S = 6.0
# Keep the closed jaws above and forward of the base during walking.
ARM_CARRY = {**dict(zip(ARM_JOINTS, (0.0, -1.7, 2.68, 0.0, -1.1, 0.0))), GRIPPER: CLOSED}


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
        self.grasp_target = self.target.copy()
        self.grasp_target[2] = max(self.target[2], MIN_GRASP_HEIGHT)
        self.pick = action.kind == "PICK"
        self.stage = "approach"
        self.timed_stage = self.stage
        self.stage_started = controller.odom_time
        self.start_height = float(controller.body_position[2])
        controller.body_crouch_target = min(0.08, max(0.0, (0.45 - self.target[2]) * 0.2))
        self.crouch = controller.body_crouch_target
        self.approach_height = self.start_height

    @property
    def released(self):
        return not self.pick and self.stage in ("retract", "recover")

    def advance(self):
        driver = self.controller
        if self.stage != self.timed_stage:
            self.timed_stage = self.stage
            self.stage_started = driver.odom_time
        elif driver.odom_time - self.stage_started >= STAGE_TIMEOUT_S:
            return "FAILED", f"gazebo_arm_stalled_{self.stage}"
        jaw = OPEN if self.pick else CLOSED
        if self.stage == "approach":
            if not driver.posture_at_target():
                return None, ""
            self.approach_height = float(driver.body_position[2])
            if not self.move(self.grasp_target + [0, 0, 0.075], jaw):
                return "FAILED", "gazebo_arm_target_unreachable"
            self.stage = "descend"
            return None, ""
        if not driver.arm_at_target():
            return None, ""
        if self.stage == "descend":
            if not self.move(self.grasp_target, jaw):
                return "FAILED", "gazebo_arm_target_unreachable"
            self.stage = "at_target"
        elif self.stage == "at_target":
            grasp = driver.grasp_point()
            if dist(grasp, self.grasp_target) > 0.08:
                return "FAILED", "gazebo_arm_missed_target"
            self.grasp_height = float(grasp[2])
            driver.arm_targets[GRIPPER] = CLOSED if self.pick else OPEN
            self.stage = "gripper"
        elif self.stage == "gripper":
            if not self.move(self.grasp_target + [0, 0, 0.13], driver.arm_targets[GRIPPER]):
                return "FAILED", "gazebo_arm_lift_unreachable"
            self.stage = "retract"
        elif self.stage == "retract":
            driver.arm_targets = dict(ARM_CARRY if self.pick else ARM_STOW)
            driver.body_crouch_target = 0.0
            self.stage = "recover"
        elif self.stage == "recover" and driver.posture_at_target():
            height = float(driver.body_position[2])
            driver.manipulation_samples.append({
                "action": "PICK" if self.pick else "PLACE",
                "commanded_crouch_m": self.crouch,
                "start_body_height_m": self.start_height,
                "approach_body_height_m": self.approach_height,
                "finish_body_height_m": height,
                "grasp_height_m": self.grasp_height,
                "finish_grasp_height_m": float(driver.grasp_point()[2]),
            })
            return "SUCCESS", "object_picked" if self.pick else "object_placed"
        return None, ""

    def move(self, point, jaw):
        driver = self.controller
        local = driver.body_rotation.inv().apply(point - driver.body_position)
        solution = driver.arm.solve(local, [driver.positions[joint] for joint in ARM_JOINTS])
        if solution is None:
            return False
        driver.arm_targets = {**solution, GRIPPER: jaw}
        return True
