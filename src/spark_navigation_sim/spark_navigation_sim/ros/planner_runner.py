"""Compile one PDDL goal with the locked OmniPlanner ROS node."""

import subprocess
import time
from array import array
from pathlib import Path

from hydra_msgs.msg import DsgUpdate
from omniplanner_msgs.msg import PddlGoalMsg
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_executor_msgs.msg import ActionSequenceMsg
from ros_system_monitor_msgs.msg import NodeInfoMsg

from ..domain.motion import STEP
from .processes import stop

PLUGIN = Path("config/planner/static_navigation.yaml")
PREFIX = "/hilbert/omniplanner_node"
PLAN_TOPIC = f"{PREFIX}/compiled_plan_out"


def compile_plan(scenario, driver, executor, directory, check_running):
    ready, plans = [], []
    goals = driver.create_publisher(PddlGoalMsg, f"{PREFIX}/visit_objects_pddl/pddl_goal", 10)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    snapshots = driver.create_publisher(DsgUpdate, f"{PREFIX}/dsg_in", qos)
    driver.create_subscription(NodeInfoMsg, f"{PREFIX}/node_status", ready.append, 10)
    driver.create_subscription(ActionSequenceMsg, PLAN_TOPIC, plans.append, 10)
    msg = DsgUpdate(full_update=True)
    msg.header.frame_id = scenario.world.frame
    msg.layer_contents = array("B", scenario.graph.to_binary(False))

    def publish_snapshot():
        msg.header.stamp = driver.get_clock().now().to_msg()
        msg.sequence_number += 1
        snapshots.publish(msg)

    timer = driver.create_timer(1.0, publish_snapshot)
    log_path = directory / "logs/omniplanner.log"
    with log_path.open("w") as log:
        process = subprocess.Popen([
            "ros2", "run", "omniplanner_ros", "omniplanner_node", "--ros-args",
            "-r", "__ns:=/hilbert", "-r", "__node:=omniplanner_node",
            "-p", f"plugin_config_path:={PLUGIN.resolve()}",
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True, cwd=directory)

    def wait_until(condition, timeout, stage):
        deadline = time.monotonic() + timeout
        while not condition():
            check_running()
            if process.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(f"OmniPlanner exited or timed out during {stage}. See {log_path}")
            executor.spin_once(timeout_sec=STEP)

    try:
        publish_snapshot()
        wait_until(lambda: goals.get_subscription_count() and ready
                   and ready[-1].status == NodeInfoMsg.NOMINAL and "Ready to plan" in ready[-1].notes,
                   20, "snapshot and goal subscription discovery")
        timer.cancel()
        print(f"Planning goal {scenario.goal}", flush=True)
        goals.publish(PddlGoalMsg(robot_id=scenario.world.robot.name, pddl_goal=scenario.goal))
        wait_until(lambda: plans, 80, "plan compilation")
        plan = plans[0]
        if not plan.plan_id or not plan.plan_id.isprintable() or any(
            char.isspace() for char in plan.plan_id
        ) or plan.robot_name != scenario.world.robot.name or not plan.actions:
            raise RuntimeError("OmniPlanner returned an invalid plan identity or empty plan")
        return plan
    finally:
        driver.destroy_timer(timer)
        stop(process)
