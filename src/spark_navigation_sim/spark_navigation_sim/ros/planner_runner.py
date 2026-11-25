"""Compile one PDDL goal with the locked OmniPlanner ROS node."""

import os
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

from hydra_msgs.msg import DsgUpdate
from omniplanner_msgs.msg import PddlGoalMsg
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_executor_msgs.msg import ActionSequenceMsg
from ros_system_monitor_msgs.msg import NodeInfoMsg

from ..adapters.dcist_messages import ground_planner_manipulation
from ..domain.motion import STEP
from .graph_publisher_node import SnapshotPublisher
from .processes import stop

PLUGIN = Path("config/planner/static_navigation.yaml")
PREFIX = "/hilbert/omniplanner_node"
PLAN_TOPIC = f"{PREFIX}/compiled_plan_out"


@contextmanager
def heracles_session(scenario, directory, check_running):
    run_id = uuid4().hex
    topic = f"/{scenario.world.robot.name}/sim/heracles/graph_{run_id}"
    log_path = directory / "logs/heracles.log"
    env = {
        **os.environ,
        "PYTHONPATH": os.pathsep.join(filter(None, (
            "/opt/heracles", "/opt/heracles-python", os.getenv("PYTHONPATH"),
        ))),
    }
    with log_path.open("w") as log:
        process = subprocess.Popen([
            sys.executable, str(Path("scripts/python/heracles_publisher.py").resolve()),
            str(directory / "resolved_scenario.yaml"), scenario.graph_checksum,
            run_id, scenario.world.frame, topic,
        ], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def check_publisher():
        check_running()
        if process.poll() is not None:
            raise RuntimeError(f"Heracles publisher exited. See {log_path}")

    try:
        yield topic, check_publisher
    finally:
        stop(process)


def receive_graph(driver, executor, topic, frame, check_running, directory):
    from spark_dsg import DynamicSceneGraph

    message = None

    def receive(msg):
        nonlocal message
        if msg.full_update and msg.header.frame_id == frame and msg.layer_contents:
            message = msg

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = driver.create_subscription(DsgUpdate, topic, receive, qos)
    try:
        deadline = time.monotonic() + 45
        while message is None:
            check_running()
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Timed out waiting for the Heracles graph. See {directory / 'logs/heracles.log'}")
            executor.spin_once(timeout_sec=STEP)
        payload = bytes(message.layer_contents)
        return DynamicSceneGraph.from_binary(payload), payload
    finally:
        driver.destroy_subscription(subscription)


def compile_plan(scenario, driver, executor, directory, check_running, graph_topic):
    frame = scenario.world.frame
    # Use the same database snapshot for compilation and pickup grounding.
    graph, payload = receive_graph(driver, executor, graph_topic, frame, check_running, directory)

    ready, plans = [], []
    goals = driver.create_publisher(PddlGoalMsg, f"{PREFIX}/visit_objects_pddl/pddl_goal", 10)
    snapshots = SnapshotPublisher(driver, f"{PREFIX}/dsg_in", frame)
    driver.create_subscription(NodeInfoMsg, f"{PREFIX}/node_status", ready.append, 10)
    driver.create_subscription(ActionSequenceMsg, PLAN_TOPIC, plans.append, 10)

    def publish_snapshot():
        snapshots.publish(payload)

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

    timer = driver.create_timer(1.0, publish_snapshot)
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
        ground_planner_manipulation(plan, graph, scenario.world)
        return plan
    finally:
        driver.destroy_timer(timer)
        stop(process)
