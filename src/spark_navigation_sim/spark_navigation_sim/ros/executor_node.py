"""ROS transport, robot TF and markers for the deterministic executor."""

import argparse
from math import cos, sin
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from robot_executor_msgs.msg import ActionDoneMsg, ActionMsg, ActionResultMsg, ActionSequenceMsg
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from ..adapters.dcist_messages import read_plan, write_done, write_result
from ..domain.motion import STEP, Simulation
from ..io.scenario_schema import InputError, load_scenario


class ExecutorNode(Node):
    def __init__(self, sim: Simulation, max_ticks: int | None = None, record_pose=None,
                 command_topic: str = "~/action_sequence"):
        self.sim = sim
        self.max_ticks = max_ticks
        self.record_pose = record_pose
        self.published = 0
        robot_name = sim.world.robot.name
        super().__init__("nav_executor", namespace=f"/{robot_name}")
        self.map = sim.world.frame
        self.odom = f"{robot_name}/odom"
        self.body = f"{robot_name}/base_link"
        self.sequence = self.create_subscription(
            ActionSequenceMsg, command_topic, self.receive, 10
        )
        self.results = self.create_publisher(ActionResultMsg, "~/action_result", 10)
        self.done = self.create_publisher(ActionDoneMsg, "/action_done", 10)
        self.markers = self.create_publisher(MarkerArray, "sim/markers", 1)
        self.static_tf = StaticTransformBroadcaster(self)
        self.dynamic_tf = TransformBroadcaster(self)
        self.static_tf.sendTransform(self.transform(self.map, self.odom))
        self.timer = self.create_timer(STEP, self.advance)

    def receive(self, msg) -> None:
        self.sim.submit(read_plan(msg, self.map))
        reason = self.sim.plan_events[-1]["reason"]
        if reason not in ("accepted", "duplicate_plan"):
            self.get_logger().warning(f"Rejected action sequence: {reason}")
        self.publish_results()

    def advance(self) -> None:
        if self.sim.active is not None:
            self.sim.step()
            if self.record_pose is not None:
                self.record_pose(self.sim)
            if self.sim.active is not None and self.max_ticks is not None and self.sim.tick >= self.max_ticks:
                self.sim.fail("scenario_timeout")
        self.publish_pose()
        self.publish_results()

    def transform(self, parent: str, child: str, x=0.0, y=0.0, yaw=0.0):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.z = sin(yaw / 2)
        transform.transform.rotation.w = cos(yaw / 2)
        return transform

    def publish_pose(self) -> None:
        sim = self.sim
        x, y = sim.point
        self.dynamic_tf.sendTransform(self.transform(self.odom, self.body, x, y, sim.yaw))
        robot = Marker(id=0, ns="robot", type=Marker.CYLINDER)
        robot.header.frame_id = self.map
        robot.header.stamp = self.get_clock().now().to_msg()
        robot.pose.position = Point(x=x, y=y, z=0.05)
        robot.pose.orientation.w = 1.0
        robot.scale.x = robot.scale.y = 2 * sim.world.robot.radius
        robot.scale.z = 0.1
        robot.color.b = robot.color.a = 1.0
        markers = [robot]
        for blocked in (False, True):
            routes = Marker(id=int(blocked), ns="routes", type=Marker.LINE_LIST)
            routes.header = robot.header
            routes.pose.orientation.w = 1.0
            routes.scale.x = 0.035
            routes.color.r = float(blocked)
            routes.color.g = float(not blocked)
            routes.color.a = 1.0
            routes.points = [
                Point(x=sim.world.waypoints[node][0], y=sim.world.waypoints[node][1])
                for edge in sim.world.edges if (edge in sim.world.blocked) == blocked
                for node in edge
            ]
            if not routes.points:
                routes.action = Marker.DELETE
            markers.append(routes)
        self.markers.publish(MarkerArray(markers=markers))

    def publish_results(self) -> None:
        for result in self.sim.results[self.published:]:
            stamp = self.get_clock().now().to_msg()
            self.results.publish(write_result(result, stamp))
            if result.status != ActionResultMsg.STATUS_PREEMPTED and result.action_type in (
                ActionMsg.FOLLOW, ActionMsg.GAZE, ActionMsg.PICK, ActionMsg.PLACE
            ):
                self.done.publish(write_done(result, stamp))
            self.published += 1


def main(args=None):
    parser = argparse.ArgumentParser(description="Listen for DCIST commands against a scenario world")
    parser.add_argument("scenario", type=Path)
    options, ros_args = parser.parse_known_args(args)
    try:
        scenario = load_scenario(options.scenario)
    except InputError as error:
        parser.error(str(error))
    rclpy.init(args=ros_args)
    try:
        node = ExecutorNode(Simulation(scenario.world, scenario.events))
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
