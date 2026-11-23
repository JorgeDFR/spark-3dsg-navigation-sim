"""Run one navigation goal through the locked author-fork planner."""

import argparse
import csv
import os
import re
import signal
import subprocess
import sys
import time
from array import array
from dataclasses import asdict
from math import dist
from pathlib import Path
from uuid import uuid4

import rclpy
import spark_dsg
import yaml
from hydra_msgs.msg import DsgUpdate
from omniplanner_msgs.msg import PddlGoalMsg
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_executor_msgs.msg import ActionResultMsg, ActionSequenceMsg
from ros_system_monitor_msgs.msg import NodeInfoMsg

from ..domain.motion import STEP, Simulation
from ..io.graph_io import load_snapshot, validate_world_binding
from ..io.results import write_json, write_jsonl
from ..io.scenario_schema import InputError, load_world, load_yaml
from .executor_node import ExecutorNode

PLUGIN = Path("config/planner/static_navigation.yaml")
PREFIX = "/hilbert/omniplanner_node"
PLAN_TOPIC = f"{PREFIX}/compiled_plan_out"


def make_fixture(path: Path) -> None:
    graph = spark_dsg.DynamicSceneGraph()
    layer_name = spark_dsg.DsgLayers.MESH_PLACES
    layer_key = spark_dsg.DsgLayers.name_to_layer_id(layer_name)
    graph.add_layer(layer_key.layer, layer_key.partition, layer_name)
    positions = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    node_ids = []
    for index, (x, y) in enumerate(positions):
        node_id = spark_dsg.NodeSymbol("P", index).value
        attributes = spark_dsg.PlaceNodeAttributes()
        attributes.position = [x, y, 0.0]
        if not graph.add_node(layer_name, node_id, attributes):
            raise RuntimeError(f"cannot add fixture node P{index}")
        node_ids.append(node_id)
    for left, right in zip(node_ids, node_ids[1:] + node_ids[:1]):
        if not graph.insert_edge(left, right):
            raise RuntimeError("cannot add fixture edge")
    graph.save(str(path), False)


def run(sim, graph, goal, process, record_pose, max_ticks):
    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    robot = ExecutorNode(sim, max_ticks, record_pose, command_topic=PLAN_TOPIC)
    driver = Node("navigation_goal_test", namespace="/hilbert")
    executor.add_node(robot)
    executor.add_node(driver)
    try:
        goals = driver.create_publisher(PddlGoalMsg, f"{PREFIX}/visit_objects_pddl/pddl_goal", 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        snapshots = driver.create_publisher(DsgUpdate, f"{PREFIX}/dsg_in", qos)
        ready, plans, results = [], [], []
        driver.create_subscription(NodeInfoMsg, f"{PREFIX}/node_status", ready.append, 10)
        driver.create_subscription(ActionSequenceMsg, PLAN_TOPIC, plans.append, 10)
        driver.create_subscription(ActionResultMsg, "/hilbert/nav_executor/action_result", results.append, 10)
        msg = DsgUpdate(full_update=True)
        msg.header.frame_id = sim.world.frame
        msg.layer_contents = array("B", graph.to_binary(False))

        def publish_snapshot():
            msg.header.stamp = driver.get_clock().now().to_msg()
            msg.sequence_number += 1
            snapshots.publish(msg)

        snapshot_timer = driver.create_timer(1.0, publish_snapshot)

        def wait_until(condition, seconds, stage):
            deadline = time.monotonic() + seconds
            while not condition():
                if process.poll() is not None:
                    raise RuntimeError(f"planner exited {process.returncode} during {stage}")
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"timed out waiting for {stage}")
                executor.spin_once(timeout_sec=STEP)

        wait_until(lambda: goals.get_subscription_count() and ready and
                   ready[-1].status == NodeInfoMsg.NOMINAL and "Ready to plan" in ready[-1].notes,
                   20, "planner snapshot and goal subscription")
        snapshot_timer.cancel()
        goals.publish(PddlGoalMsg(robot_id="hilbert", pddl_goal=goal))
        wait_until(lambda: plans, 80, "compiled plan")
        plan = plans[0]
        if not plan.plan_id or plan.robot_name != "hilbert" or not plan.actions:
            raise RuntimeError("planner must emit a nonempty plan with a valid identity for hilbert")
        if any(action.action_type != "FOLLOW" for action in plan.actions):
            raise RuntimeError("planner emitted an unsupported action")
        wait_until(lambda: len(results) >= len(plan.actions), max_ticks * STEP + 10, "action results")
        if len(results) != len(plan.actions) or any(
               result.plan_id != plan.plan_id or result.robot_name != "hilbert"
               or result.action_index != index or result.status != ActionResultMsg.STATUS_SUCCESS
               for index, result in enumerate(results)):
            raise RuntimeError(f"invalid or unsuccessful planner feedback: {sim.results}")
    finally:
        executor.shutdown()
        driver.destroy_node()
        robot.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dsg", type=Path)
    parser.add_argument("--world", type=Path, default=Path("config/worlds/office_loop.yaml"))
    parser.add_argument("--goal-waypoint", default="c")
    args = parser.parse_args()
    directory = Path("/home/spark/output/runs") / f"static_pddl__{uuid4().hex}"
    directory.mkdir(parents=True)
    logs = directory / "logs"
    logs.mkdir()
    os.environ["ROS_LOG_DIR"] = str(logs.resolve())
    outcome = {"scenario_outcome": "ERROR", "mission_completion_success": False}
    sim = None
    try:
        graph_path = args.dsg or directory / "fixture.dsg.json"
        if args.dsg is None:
            make_fixture(graph_path)
        graph, checksum = load_snapshot(graph_path)
        world_data = load_yaml(args.world)
        validate_world_binding(graph, world_data, "MESH_PLACES")
        world = load_world(world_data)
        if world.robot.name != "hilbert" or args.goal_waypoint not in world.waypoints:
            raise InputError("expected robot hilbert and a named goal waypoint from the world")
        target = world.waypoints[args.goal_waypoint]
        node_id = int(world_data["navigation"]["waypoints"][args.goal_waypoint]["dsg_node"])
        symbol = graph.get_node(node_id).id.str(True)
        if not re.fullmatch("P[0-9]+", symbol):
            raise InputError("GotoObjectDomain requires an uppercase P mesh-place node for the goal")
        goal = f"(visited-place {symbol.lower()})"
        sim = Simulation(world)
        (directory / "source_graph.sha256").write_text(f"{checksum}  {graph_path}\n")
        (directory / "resolved_world.yaml").write_text(yaml.safe_dump(world_data))
        write_json(directory / "run_metadata.json", {
            "mode": "planner_ros", "pddl_goal": goal, "plugin_config": str(PLUGIN),
            "backend": "nav_only", "ros_distro": os.getenv("ROS_DISTRO"),
        })
        locks = Path("dependencies/locks")
        write_json(directory / "upstream_versions.json", {
            key: yaml.safe_load((locks / name).read_text())
            for key, name in (("core", "v1.lock.repos"), ("graph", "graph.lock.repos"),
                              ("planner", "planner.lock.repos"))
        })
        started = time.monotonic()
        with (logs / "omniplanner.log").open("w") as planner_log, (
            directory / "robot_poses.csv"
        ).open("w", newline="") as trace:
            writer = csv.writer(trace)
            writer.writerow(("tick", "elapsed_s", "x", "y", "yaw"))

            def record(state):
                writer.writerow((state.tick, round(state.tick * STEP, 9), *state.point, state.yaw))

            record(sim)
            with subprocess.Popen([
                "ros2", "run", "omniplanner_ros", "omniplanner_node", "--ros-args",
                "-r", "__ns:=/hilbert", "-r", "__node:=omniplanner_node",
                "-p", f"plugin_config_path:={PLUGIN.resolve()}",
            ], stdout=planner_log, stderr=subprocess.STDOUT, start_new_session=True) as planner:
                try:
                    run(sim, graph, goal, planner, record, max_ticks=600)
                finally:
                    if planner.poll() is None:
                        os.killpg(planner.pid, signal.SIGINT)
                        try:
                            planner.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            os.killpg(planner.pid, signal.SIGKILL)
        position_error = dist(sim.point, target)
        if sim.distance <= 0 or position_error > sim.world.robot.tolerance:
            raise RuntimeError(f"goal not reached with nonzero movement (error {position_error:.3f} m)")
        write_json(directory / "metrics.json", {
            "distance_traveled_m": sim.distance, "goal_position_error_m": position_error,
            "simulated_elapsed_s": round(sim.tick * STEP, 9),
            "runtime_elapsed_s": time.monotonic() - started,
        })
        outcome = {"scenario_outcome": "PASS", "mission_completion_success": True,
                   "reason": "waypoints_reached"}
    except (Exception, KeyboardInterrupt) as error:
        outcome["reason"] = str(error) or type(error).__name__
    finally:
        if sim is not None:
            write_jsonl(directory / "plan_events.jsonl", sim.plan_events)
            write_jsonl(directory / "executed_actions.jsonl", map(asdict, sim.results))
            write_jsonl(directory / "world_events.jsonl", sim.world_events)
        write_json(directory / "result.json", outcome)
    planner_log = logs / "omniplanner.log"
    if not outcome["mission_completion_success"] and planner_log.is_file():
        tail = planner_log.read_text(errors="replace").splitlines()[-30:]
        print("\n".join(tail), file=sys.stderr)
    print(f"{outcome['scenario_outcome']} ({outcome['reason']}): {directory}", flush=True)
    return 0 if outcome["mission_completion_success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
