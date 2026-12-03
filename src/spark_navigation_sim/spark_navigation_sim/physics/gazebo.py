"""Own the Gazebo process, bridge, and target controller for a scenario run."""

import json
from dataclasses import asdict
import os
import shlex
import subprocess
import time
from contextlib import contextmanager
from math import atan2, cos, dist, hypot, isfinite, sin
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from ..domain.motion import normalize
from ..ros.processes import stop
from .arm import Manipulation, SpotArm
from .gait import BODY_HEIGHT, ChampGait
from .model import ARM_JOINTS, ARM_STOW, GRIPPER, WORLD_NAME, write_robot, write_world


class GazeboController:
    PERIOD_S = 0.02

    def __init__(self, node, sim, robot_xml, joints, limits):
        self.sim = sim
        self.positions = {}
        self.odom_frame = f"{sim.world.robot.name}/gazebo_floor"
        self.body_position = None
        self.body_rotation = None
        self.body_rpy = (0.0, 0.0, 0.0)
        self.body_stamp = self.joint_stamp = float("-inf")
        self.odom_time = self.command_time = None
        self.odom_samples = 0
        self.joint_ranges = {}
        self.champ = ChampGait(sim.speed_limits)
        self.command = (0.0, 0.0, 0.0)
        self.body_crouch = self.body_crouch_target = 0.0
        self.leg_commands = {}
        self.manipulation_samples = []
        self.arm = SpotArm(robot_xml, limits)
        self.arm_targets = dict(ARM_STOW)
        self.arm_commands = dict(ARM_STOW)
        self.joints = joints
        self.limits = limits
        self.publisher = node.create_publisher(Float64MultiArray, "joint_targets/commands", 10)
        self.visual_joints = node.create_publisher(JointState, "physics/visual_joint_states", 10)
        self.clock = node.get_clock()
        node.create_subscription(Odometry, "physics/odom", self.on_odom, qos_profile_sensor_data)
        node.create_subscription(JointState, "joint_state_broadcaster/joint_states", self.on_joints,
                                 qos_profile_sensor_data)
        node.create_timer(self.PERIOD_S, self.advance)

    def on_odom(self, msg):
        pose = msg.pose.pose
        p, q = pose.position, pose.orientation
        quaternion = (q.x, q.y, q.z, q.w)
        stamp = msg.header.stamp
        sample_time = stamp.sec + stamp.nanosec * 1e-9
        if (msg.header.frame_id != self.odom_frame
                or msg.child_frame_id != f"{self.sim.world.robot.name}/base_link"
                or not all(map(isfinite, (p.x, p.y, p.z, *quaternion))) or not any(quaternion)
                or (self.odom_time is not None and sample_time <= self.odom_time)):
            return
        self.body_position = np.array([p.x, p.y, p.z])
        self.body_rotation = Rotation.from_quat(quaternion)
        self.body_rpy = self.body_rotation.as_euler("xyz")
        self.body_stamp = time.monotonic()
        self.odom_time = sample_time
        self.odom_samples += 1
        self.sim.observe_base((p.x, p.y), self.body_rpy[2], sample_time)

    def on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if not all(name in positions and isfinite(positions[name]) for name in self.joints):
            return
        self.positions = positions
        self.joint_stamp = time.monotonic()
        if self.sim.active is not None:
            for name in self.joints:
                position = positions[name]
                low, high = self.joint_ranges.get(name, (position, position))
                self.joint_ranges[name] = (min(low, position), max(high, position))
        # Match the executor's wall-clock transforms while preserving Gazebo's measured angles.
        msg.header.stamp = self.clock.now().to_msg()
        self.visual_joints.publish(msg)

    @staticmethod
    def fresh(stamp):
        return time.monotonic() - stamp < 1.5

    def healthy(self):
        return (
            self.body_position is not None and self.fresh(self.body_stamp) and self.fresh(self.joint_stamp)
            and 0.28 < self.body_position[2] < 0.80 and max(map(abs, self.body_rpy[:2])) < 0.55
        )

    def ready(self):
        return self.healthy() and self.publisher.get_subscription_count() > 0

    def grasp_point(self):
        local, _ = self.arm.forward([self.positions[joint] for joint in ARM_JOINTS])
        return self.body_position + self.body_rotation.apply(local)

    def arm_at_target(self):
        return all(abs(self.positions[name] - target) <= 0.06 for name, target in self.arm_targets.items())

    def posture_at_target(self):
        return (self.body_crouch == self.body_crouch_target and not any(self.command)
                and bool(self.leg_commands)
                and all(abs(self.positions[name] - target) <= 0.04
                        for name, target in self.leg_commands.items()))

    def start_manipulation(self, action):
        return Manipulation(self, action)

    def hold(self):
        self.command = (0.0, 0.0, 0.0)
        self.body_crouch_target = 0.0
        self.arm_targets = {name: self.positions.get(name, value) for name, value in self.arm_targets.items()}
        self.arm_commands = dict(self.arm_targets)

    def advance(self):
        dt = 0.0
        if self.odom_time is not None and self.command_time is not None:
            dt = max(0.0, min(0.1, self.odom_time - self.command_time))
        self.command_time = self.odom_time
        roll, pitch, yaw = self.body_rpy
        requested = (0.0, 0.0, 0.0)
        if self.sim.motion_goal is not None and self.body_crouch == 0.0 and self.healthy():
            target, heading = self.sim.motion_goal
            x = y = 0.0
            if target is not None:
                dx, dy = target[0] - self.sim.point[0], target[1] - self.sim.point[1]
                direction = atan2(dy, dx)
                # A very short stride can rock the legs without moving the base.
                requested_speed = self.sim.motion_speed
                if requested_speed is None:
                    requested_speed = max(0.05, hypot(dx, dy) * 0.7)
                speed = min(self.sim.speed_limits.max_linear_speed_mps, requested_speed)
                x = speed * cos(direction - yaw)
                y = speed * sin(direction - yaw)
            turn_limit = self.sim.speed_limits.max_angular_speed_radps
            angular = max(-turn_limit, min(turn_limit, normalize(heading - yaw) * 0.7))
            requested = (x, y, angular)
        smoothing = min(1.0, dt / 0.16)
        self.command = tuple(current + (target - current) * smoothing
                             for current, target in zip(self.command, requested))
        if max(map(abs, self.command)) <= 0.005 and not any(requested):
            self.command = (0.0, 0.0, 0.0)
        if not any(self.command):
            limit = 0.08 * dt
            delta = self.body_crouch_target - self.body_crouch
            self.body_crouch = (self.body_crouch_target if abs(delta) <= limit
                               else self.body_crouch + max(-limit, min(limit, delta)))
        self.leg_commands = self.champ.targets(dt, *self.command, roll, pitch, crouch=self.body_crouch)
        for joint, target in self.arm_targets.items():
            speed = 1.4 if joint == GRIPPER else 0.95
            limit = speed * dt
            self.arm_commands[joint] += max(-limit, min(limit, target - self.arm_commands[joint]))
        targets = {**self.leg_commands, **self.arm_commands}
        self.publisher.publish(Float64MultiArray(data=[
            float(max(self.limits[joint][0], min(self.limits[joint][1], targets[joint])))
            for joint in self.joints
        ]))


@contextmanager
def gazebo_session(sim, driver, executor, output, scratch, check_running):
    directory = scratch / "gazebo"
    directory.mkdir()
    processes = []
    env = {**os.environ, "GZ_PARTITION": output.name, "GZ_HOMEDIR": str(directory),
           "XDG_CONFIG_HOME": str(directory), "XDG_CACHE_HOME": str(directory / "cache"),
           "ROS_LOG_DIR": str(scratch / "logs")}
    namespace = driver.get_namespace()
    robot = sim.world.robot
    share = Path(get_package_share_directory("spot_description"))
    descriptions = directory / "robot_state_publisher.yaml"

    def launch(name, args):
        with (directory / f"{name}.log").open("w") as log:
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, env=env,
                                    cwd=directory, start_new_session=True)
        processes.append(proc)
        return proc

    def finish(name, args, timeout):
        proc = launch(name, args)
        deadline = time.monotonic() + timeout
        while proc.poll() is None and time.monotonic() < deadline:
            check_running()
            executor.spin_once(timeout_sec=0.05)
        if proc.poll() != 0:
            raise RuntimeError(f"Gazebo {name} failed or timed out")

    try:
        with (directory / "xacro.log").open("w") as log:
            xacro = subprocess.run(
                ["ros2", "run", "xacro", "xacro", str(share / "urdf/spot.urdf.xacro"), "arm:=true"],
                check=True, stdout=subprocess.PIPE, stderr=log, text=True, timeout=20, env=env, cwd=directory,
            )
        root = ET.fromstring(xacro.stdout)
        model_path, joints, limits = write_robot(root, share, directory, namespace)
        world = directory / "world.sdf"
        write_world(world, sim.world)
        controller = GazeboController(driver, sim, root, joints, limits)
        sim.controller = controller

        descriptions.write_text(yaml.safe_dump({
            f"{namespace}/spark_gazebo_state": {"ros__parameters": {"robot_description": model_path.read_text()}},
        }))
        launch("robot_state_publisher", [
            "ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args",
            "-r", f"__ns:={namespace}", "-r", "__node:=spark_gazebo_state",
            "-r", "robot_description:=physics/robot_description", "-r", "/tf:=physics/tf",
            "-r", "/tf_static:=physics/tf_static", "--params-file", str(descriptions),
        ])
        launch("gazebo", [
            "ros2", "launch", "ros_gz_sim", "gz_sim.launch.py",
            f"gz_args:=-r -s {shlex.quote(str(world))}",
            "on_exit_shutdown:=true",
        ])
        launch("bridge", [
            "ros2", "run", "ros_gz_bridge", "parameter_bridge",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            f"{namespace}/physics/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        ])
        services = tuple(processes)
        finish("spawn", [
            "ros2", "run", "ros_gz_sim", "create", "-world", WORLD_NAME, "-name", robot.name,
            "-file", str(model_path), "-x", str(robot.initial[0]), "-y", str(robot.initial[1]),
            "-z", str(BODY_HEIGHT + 0.01), "-Y", str(robot.yaw),
        ], 40)
        finish("controllers", [
            "ros2", "run", "controller_manager", "spawner", "joint_state_broadcaster", "joint_targets",
            "-c", f"{namespace}/controller_manager", "--controller-manager-timeout", "30",
            "--param-file", str(directory / "controllers.yaml"),
        ], 45)
        deadline = time.monotonic() + 20
        standing_since = None
        while True:
            check_running()
            if controller.ready():
                standing_since = controller.odom_time if standing_since is None else standing_since
                if controller.odom_time - standing_since >= 0.5:
                    break
            else:
                standing_since = None
            if any(proc.poll() is not None for proc in services) or time.monotonic() >= deadline:
                raise RuntimeError("Gazebo never reported standing Spot and joint feedback")
            executor.spin_once(timeout_sec=0.05)
        (directory / "topic-list.txt").write_text("".join(
            f"{topic} [{', '.join(types)}]\n" for topic, types in sorted(driver.get_topic_names_and_types())
        ))
        if dist(sim.point, robot.initial) > sim.planar_tolerance:
            raise RuntimeError(f"Gazebo standing pose {sim.point} disagrees with spawn pose {robot.initial}")
        yield
    finally:
        try:
            if sim.controller is not None:
                controller = sim.controller
                sim.final_body_transform = sim.body_transform
                sim.final_joint_positions = dict(controller.positions)
                if sim.held_object and controller.healthy():
                    sim.final_held_object_position = sim.held_object_position
                feedback = output / "gazebo" / "feedback.json"
                feedback.parent.mkdir()
                feedback.write_text(json.dumps({
                    "gait": "champ",
                    "speed_limits": asdict(sim.speed_limits),
                    "peak_odometry_speed": {
                        "linear_mps": sim.peak_linear_speed,
                        "angular_radps": sim.peak_angular_speed,
                    },
                    "spline_turns_completed": sim.spline_turns_completed,
                    "odom_samples": controller.odom_samples, "odom_frame": controller.odom_frame,
                    "map_frame": sim.world.frame,
                    "joint_ranges_rad": controller.joint_ranges,
                    "manipulation": controller.manipulation_samples,
                }, indent=2, sort_keys=True) + "\n")
        finally:
            sim.controller = None
            for proc in reversed(processes):
                stop(proc)
