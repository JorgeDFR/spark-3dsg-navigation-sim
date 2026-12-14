"""Manage the locked OmniPlanner ROS node for a planning attempt."""

import os
import re
import subprocess
import sys
import time
from contextlib import contextmanager
from copy import copy
from dataclasses import dataclass, replace
from pathlib import Path
from uuid import uuid4

import spark_dsg
import yaml
from hydra_msgs.msg import DsgUpdate
from omniplanner_msgs.msg import PddlGoalMsg, RegionPlanStatus, RegionReplanRequest
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_executor_msgs.msg import ActionResultMsg, ActionSequenceMsg
from ros_system_monitor_msgs.msg import NodeInfoMsg
from std_srvs.srv import Trigger

from ..adapters.dcist_messages import read_plan, write_plan
from ..domain.motion import STEP
from ..domain.planner_path import completed_source_actions, merge_follow_actions
from ..io.graph_io import object_symbol
from ..io.heracles_scene import HELD_OBJECT_PLANNING, OBJECT_PLANNING, set_planning_metadata
from ..io.scenario_schema import MESH_NAVIGATION
from .executor_node import RESULT_QOS
from .graph_publisher_node import SnapshotPublisher
from .plan_output import show_planning, show_timing
from .processes import stop

PLUGIN = Path("config/planner/static_navigation.yaml")
PREFIX = "/hilbert/omniplanner_node"
PLAN_TOPIC = f"{PREFIX}/compiled_plan_out"
FEEDBACK_TOPIC = f"{PREFIX}/executor_feedback"


@dataclass(frozen=True)
class PlannerPlan:
    command: ActionSequenceMsg
    waypoint_counts: tuple[tuple[int, ...], ...]


def prepare_plan(message, world):
    plan, waypoint_counts = merge_follow_actions(read_plan(message, world.frame), world)
    if len(plan.actions) == len(message.actions):
        return PlannerPlan(message, waypoint_counts)
    command = copy(message)
    actions = []
    start = 0
    for action, group in zip(plan.actions, waypoint_counts, strict=True):
        if len(group) == 1:
            actions.append(message.actions[start])
        else:
            merged = write_plan(replace(plan, actions=(action,)), world.frame, message.header.stamp)
            actions.append(merged.actions[0])
        start += len(group)
    command.actions = actions
    return PlannerPlan(command, waypoint_counts)


@contextmanager
def heracles_session(scenario, directory, check_running, *, logs, chat=False):
    run_id = uuid4().hex
    topic = f"/{scenario.world.robot.name}/sim/heracles/graph_{run_id}"
    log_path = logs / "heracles.log"
    env = {
        **os.environ, "ROS_LOG_DIR": str(logs),
        "PYTHONPATH": os.pathsep.join(filter(None, (
            "/opt/heracles", "/opt/heracles-python", os.getenv("PYTHONPATH"),
        ))),
    }
    world_args = []
    if scenario.world_data["navigation"]["source"] == MESH_NAVIGATION:
        world_path = directory / "resolved_world.yaml"
        world_path.write_text(yaml.safe_dump(scenario.world_data), encoding="utf-8")
        world_args = ["--world", str(world_path)]
    with log_path.open("w") as log:
        process = subprocess.Popen([
            sys.executable, str(Path("scripts/python/heracles_publisher.py").resolve()),
            str(directory / "resolved_scenario.yaml"), scenario.graph_checksum,
            scenario.world.robot.name, str(scenario.world.elevation(scenario.world.robot.initial)),
            scenario.world.frame, topic, *world_args, *(["--chat"] if chat else []),
        ], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True, cwd=logs.parent)

    def check_publisher():
        check_running()
        if process.poll() is not None:
            raise RuntimeError("Heracles publisher exited")

    try:
        yield topic, check_publisher
    finally:
        stop(process)


def receive_snapshot(driver, executor, topic, frame, check_running, *, minimum_sequence=0):
    message = None

    def receive(msg):
        nonlocal message
        if (msg.full_update and msg.header.frame_id == frame and msg.layer_contents
                and msg.sequence_number >= minimum_sequence):
            message = msg

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = driver.create_subscription(DsgUpdate, topic, receive, qos)
    try:
        deadline = time.monotonic() + 45
        while message is None:
            check_running()
            if time.monotonic() >= deadline:
                raise RuntimeError("Timed out waiting for the Heracles graph")
            executor.spin_once(timeout_sec=STEP)
        return bytes(message.layer_contents)
    finally:
        driver.destroy_subscription(subscription)


def reset_heracles(driver, executor, topic, frame, check_running):
    return sync_heracles(driver, executor, topic, frame, check_running, "reset")


def sync_heracles(driver, executor, topic, frame, check_running, operation):
    client = driver.create_client(Trigger, f"{topic}/{operation}")
    deadline = time.monotonic() + 45

    def wait():
        check_running()
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Timed out during Heracles graph {operation}")
        executor.spin_once(timeout_sec=STEP)

    try:
        while not client.service_is_ready():
            wait()
        response = client.call_async(Trigger.Request())
        while not response.done():
            wait()
        result = response.result()
        if not result.success:
            raise RuntimeError(f"Heracles {operation} failed: {result.message}")
        return receive_snapshot(driver, executor, topic, frame, check_running, minimum_sequence=int(result.message))
    finally:
        driver.destroy_client(client)


def planner_snapshot(updated, previous, held_object):
    if held_object is None:
        return updated

    # The live scene omits carried objects. OmniPlanner still looks up the
    # held goal symbol while grounding a replacement plan.
    symbol = object_symbol(held_object)
    node_id = symbol.value
    graph = spark_dsg.DynamicSceneGraph.from_binary(updated)
    if graph.find_node(node_id) is not None:
        return updated
    old_graph = spark_dsg.DynamicSceneGraph.from_binary(previous)
    old_node = old_graph.get_node(node_id)
    if not graph.add_node("OBJECTS", node_id, old_node.attributes):
        raise RuntimeError(f"Could not retain held object {held_object} for OmniPlanner")
    held_planning = graph.metadata.get().get(HELD_OBJECT_PLANNING, {})
    if symbol.str(True) in held_planning:
        set_planning_metadata(graph.get_node(node_id).attributes.metadata, OBJECT_PLANNING,
                              held_planning[symbol.str(True)])
    return graph.to_binary(False)


@contextmanager
def planner_session(scenario, driver, executor, recorder, check_running, graph_topic, *, chat=False, held_object=None):
    scratch = recorder.scratch
    logs = scratch / "logs"
    frame = scenario.world.frame
    payload = receive_snapshot(driver, executor, graph_topic, frame, check_running)
    source_payload = payload
    repair = chat or scenario.data.get("replanning", False)
    ready, plans, statuses = [], [], []
    latest = None
    goals = driver.create_publisher(PddlGoalMsg, f"{PREFIX}/visit_objects_pddl/pddl_goal", 10)
    snapshots = SnapshotPublisher(driver, f"{PREFIX}/dsg_in", frame)

    def heartbeat(msg):
        ready[:] = [msg]

    def receive_plan(msg):
        nonlocal latest
        latest = prepare_plan(msg, scenario.world)
        plans.append(latest)

    driver.create_subscription(NodeInfoMsg, f"{PREFIX}/node_status", heartbeat, 10)
    driver.create_subscription(ActionSequenceMsg, PLAN_TOPIC, receive_plan, 10)
    requests = None
    if repair:
        requests = driver.create_publisher(RegionReplanRequest, f"{PREFIX}/replan_request", 10)
        feedback = driver.create_publisher(ActionResultMsg, FEEDBACK_TOPIC, RESULT_QOS)
        driver.create_subscription(RegionPlanStatus, f"{PREFIX}/region_plan_status", statuses.append, 10)

        def forward_result(msg):
            # OmniPlanner indexes its original symbolic actions, while ROS clients see the merged plan.
            if (
                latest is None or msg.plan_id != latest.command.plan_id
                or msg.robot_name != latest.command.robot_name
                or not 0 <= msg.action_index < len(latest.waypoint_counts)
                or msg.status == ActionResultMsg.STATUS_PREEMPTED
            ):
                return
            start = completed_source_actions(latest.waypoint_counts, msg.action_index)
            count = (len(latest.waypoint_counts[msg.action_index])
                     if msg.status == ActionResultMsg.STATUS_SUCCESS else 1)
            for index in range(start, start + count):
                result = copy(msg)
                result.action_index = index
                feedback.publish(result)

        driver.create_subscription(
            ActionResultMsg, f"/{scenario.world.robot.name}/nav_executor/action_result", forward_result, RESULT_QOS,
        )

        def forward(msg):
            nonlocal payload, source_payload
            if msg.full_update and msg.header.frame_id == frame and msg.layer_contents:
                updated = bytes(msg.layer_contents)
                if updated != source_payload:
                    source_payload = updated
                    carried = held_object() if held_object is not None else None
                    payload = planner_snapshot(updated, payload, carried)
                    snapshots.publish(payload)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        driver.create_subscription(DsgUpdate, graph_topic, forward, qos)

    log_path = logs / "omniplanner.log"
    with log_path.open("w") as log:
        process = subprocess.Popen([
            "ros2", "run", "omniplanner_ros", "omniplanner_node", "--ros-args",
            "-r", "__ns:=/hilbert", "-r", "__node:=omniplanner_node",
            "-p", f"plugin_config_path:={PLUGIN.resolve()}",
            "-p", f"enable_region_repair:={'true' if repair else 'false'}",
            "-p", "region_indexed_feedback:=true",
            "-r", f"/{scenario.world.robot.name}/nav_executor/action_result:={FEEDBACK_TOPIC}",
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True, cwd=scratch,
            env={**os.environ, "ROS_LOG_DIR": str(logs)})

    def wait_until(condition, timeout, stage):
        deadline = time.monotonic() + timeout
        while not condition():
            check_running()
            if process.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(f"OmniPlanner exited or timed out during {stage}")
            executor.spin_once(timeout_sec=STEP)

    def send(publisher, message, reason=None):
        nonlocal log_offset, started
        if not chat:
            show_planning(reason)
        log_offset = log_path.stat().st_size
        started = time.monotonic()
        publisher.publish(message)

    def report_timing(plan_id, status):
        nonlocal started
        total = time.monotonic() - started
        started = None
        with log_path.open("rb") as log:
            log.seek(log_offset)
            values = re.findall(rb"^INFO:dsg_pddl\.planning\.solver:PDDL_SOLVER_WALL_SECONDS ([0-9.]+)$",
                                log.read(), re.MULTILINE)
        solver = float(values[-1]) if values else None
        recorder.record_planning(plan_id, status, total, solver)
        if not chat:
            show_timing(total, solver, status)

    def request_goal(goal):
        send(goals, PddlGoalMsg(robot_id=scenario.world.robot.name, pddl_goal=goal))

    log_offset = 0
    started = None
    timer = driver.create_timer(1.0, lambda: snapshots.publish(payload))
    try:
        snapshots.publish(payload)
        wait_until(lambda: goals.get_subscription_count() and ready
                   and ready[-1].status == NodeInfoMsg.NOMINAL and "Ready to plan" in ready[-1].notes
                   and (requests is None or (requests.get_subscription_count() and feedback.get_subscription_count())),
                   20, "snapshot and goal subscription discovery")
        if not chat:
            timer.cancel()
            request_goal(scenario.goal)
        yield plans, statuses, requests, wait_until, send, report_timing, request_goal
    finally:
        try:
            if started is not None:
                report_timing(None, "no response")
        finally:
            driver.destroy_timer(timer)
            stop(process)


def validate_plan(plan, robot):
    if (not plan.plan_id or not plan.plan_id.isprintable() or any(
            char.isspace() for char in plan.plan_id)
            or plan.robot_name != robot or not plan.actions):
        raise RuntimeError("OmniPlanner returned an invalid plan identity or empty plan")


def compile_plan(scenario, driver, executor, recorder, check_running, graph_topic):
    with planner_session(scenario, driver, executor, recorder, check_running, graph_topic) as session:
        plans, _, _, wait_until, _, report_timing, _ = session
        wait_until(lambda: plans, 80, "plan compilation")
        plan = plans[0].command
        report_timing(plan.plan_id, "planned" if plan.actions else "empty plan")
        validate_plan(plan, scenario.world.robot.name)
        return plan
