"""ROS transport, robot TF and markers for the deterministic executor."""

import argparse
from itertools import product
from math import cos, sin
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile
from robot_executor_msgs.msg import ActionDoneMsg, ActionMsg, ActionResultMsg, ActionSequenceMsg
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from ..adapters.dcist_messages import read_plan, write_done, write_result
from ..domain.motion import STEP, Simulation
from ..io.scenario_schema import InputError, load_scenario
from .marker_palette import BLOCKED_EDGE, OBSTACLE_BOX, OPEN_EDGE, ROBOT_FOOTPRINT
from .plan_output import show_plan, show_result

# A failed or replaced plan can publish every remaining result in one callback.
RESULT_QOS = QoSProfile(history=HistoryPolicy.KEEP_ALL)


class ExecutorNode(Node):
    def __init__(self, sim: Simulation, max_ticks: int | None = None, record_pose=None,
                 command_topic: str = "~/action_sequence", accept_commands: bool = True, report_progress: bool = False):
        self.sim = sim
        self.max_ticks = max_ticks
        self.record_pose = record_pose
        self.published = 0
        self.action_display = None
        self.accept_commands = accept_commands
        self.expected_plan_id = None
        self.report_progress = report_progress
        self.reported_plan_size = 0
        robot_name = sim.world.robot.name
        super().__init__("nav_executor", namespace=f"/{robot_name}")
        self.map = sim.world.frame
        self.odom = f"{robot_name}/odom"
        self.body = f"{robot_name}/base_link"
        self.sequence = self.create_subscription(
            ActionSequenceMsg, command_topic, self.receive, 10
        )
        self.results = self.create_publisher(ActionResultMsg, "~/action_result", RESULT_QOS)
        self.done = self.create_publisher(ActionDoneMsg, "/action_done", 10)
        self.markers = self.create_publisher(MarkerArray, "sim/markers", 1)
        self.static_tf = StaticTransformBroadcaster(self)
        self.dynamic_tf = TransformBroadcaster(self)
        self.static_tf.sendTransform(self.transform(self.map, self.odom))
        self.timer = self.create_timer(STEP, self.advance)

    def prepare_attempt(self, sim, record_pose):
        self.sim = sim
        self.record_pose = record_pose
        self.published = 0
        self.reported_plan_size = 0
        self.publish_pose()
        if self.action_display is not None:
            self.action_display.reset()

    def receive(self, msg) -> None:
        if not self.accept_commands:
            self.get_logger().warning("Ignoring action sequence while waiting to start")
            return
        if self.expected_plan_id is not None and msg.plan_id != self.expected_plan_id:
            return
        plan = read_plan(msg, self.map)
        self.sim.submit(plan)
        reason = self.sim.plan_events[-1]["reason"]
        if reason not in ("accepted", "duplicate_plan"):
            self.get_logger().warning(f"Rejected action sequence: {reason}")
        self.publish_results()
        if reason == "accepted":
            if self.report_progress:
                self.reported_plan_size = len(plan.actions)
                show_plan(plan)
            if self.action_display is not None:
                self.action_display.update(plan)

    def advance(self) -> None:
        if self.sim.active is not None:
            tick = self.sim.tick
            self.sim.step()
            if self.record_pose is not None and self.sim.tick != tick:
                self.record_pose(self.sim)
            if self.sim.active is not None and self.max_ticks is not None and self.sim.tick >= self.max_ticks:
                self.sim.fail("scenario_timeout")
        self.publish_pose()
        self.publish_results()
        if self.action_display is not None:
            self.action_display.update()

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
        elevation = sim.elevation
        body = self.transform(self.odom, self.body, x, y, sim.yaw)
        body.transform.translation.z = elevation
        measured_pose = getattr(sim, "body_transform", None)
        if measured_pose is not None:
            body.transform.translation.z, (qx, qy, qz, qw) = measured_pose
            body.transform.rotation.x, body.transform.rotation.y = qx, qy
            body.transform.rotation.z, body.transform.rotation.w = qz, qw
        self.dynamic_tf.sendTransform(body)
        robot = Marker(id=0, ns="robot", type=Marker.CYLINDER)
        robot.header.frame_id = self.map
        robot.header.stamp = self.get_clock().now().to_msg()
        robot.pose.position = Point(x=x, y=y, z=elevation + 0.05)
        robot.pose.orientation.w = 1.0
        robot.scale.x = robot.scale.y = 2 * sim.world.robot.radius
        robot.scale.z = 0.1
        robot.color.r, robot.color.g, robot.color.b, robot.color.a = ROBOT_FOOTPRINT
        markers = [robot]
        for blocked in (False, True):
            routes = Marker(id=int(blocked), ns="routes", type=Marker.LINE_LIST)
            routes.header = robot.header
            routes.pose.orientation.w = 1.0
            routes.scale.x = 0.040 if blocked else 0.018
            routes.color.r, routes.color.g, routes.color.b, routes.color.a = BLOCKED_EDGE if blocked else OPEN_EDGE
            routes.points = [
                Point(x=sim.world.waypoints[node][0], y=sim.world.waypoints[node][1],
                      z=sim.world.elevations.get(node, 0.0))
                for edge in sim.world.edges if (edge in sim.world.blocked) == blocked
                for node in edge
            ]
            if not routes.points:
                routes.action = Marker.DELETE
            markers.append(routes)
        boxes = Marker(id=0, ns="obstacle_boxes", type=Marker.LINE_LIST, header=robot.header)
        boxes.pose.orientation.w = 1.0
        boxes.scale.x = 0.035
        boxes.color.r, boxes.color.g, boxes.color.b, boxes.color.a = OBSTACLE_BOX
        for obstacle in sim.world.obstacles.values():
            corners = [
                Point(x=x, y=y, z=z)
                for x, y, z in product(*(
                    (center - size / 2, center + size / 2)
                    for center, size in zip(obstacle.center, obstacle.size)
                ))
            ]
            for index, corner in enumerate(corners):
                for axis_bit in (1, 2, 4):
                    if (index & axis_bit) == 0:
                        boxes.points.extend((corner, corners[index | axis_bit]))
        if not boxes.points:
            boxes.action = Marker.DELETE
        markers.append(boxes)
        self.markers.publish(MarkerArray(markers=markers))

    def publish_results(self) -> None:
        for result in self.sim.results[self.published:]:
            if self.report_progress:
                show_result(result, self.sim.tick, self.reported_plan_size)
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
