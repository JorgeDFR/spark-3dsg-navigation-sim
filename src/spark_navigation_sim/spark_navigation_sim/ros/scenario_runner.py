"""Exercise the live DDS contract and record one finite scenario."""

import argparse
import os
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from robot_executor_msgs.msg import ActionResultMsg, ActionSequenceMsg

from ..adapters.dcist_messages import write_plan
from ..domain.motion import STEP, Simulation
from ..io.results import RunRecorder
from ..io.scenario_schema import InputError, load_scenario
from .executor_node import ExecutorNode


def run(scenario, sim, record_pose):
    expected_count = len(scenario.plan.actions)
    desired_id = scenario.plan.plan_id
    received = []
    prefix = f"/{scenario.plan.robot}/nav_executor"
    rclpy.init(args=[])
    try:
        executor = SingleThreadedExecutor()
        robot = ExecutorNode(sim, scenario.max_ticks, record_pose)
        driver = Node("scenario_driver", namespace=f"/{scenario.plan.robot}")
        executor.add_node(robot)
        executor.add_node(driver)
        publisher = driver.create_publisher(ActionSequenceMsg, f"{prefix}/action_sequence", 10)

        def result_callback(msg):
            if msg.plan_id == desired_id:
                received.append(msg)

        driver.create_subscription(ActionResultMsg, f"{prefix}/action_result", result_callback, 10)
        try:
            startup_deadline = time.monotonic() + 10
            while publisher.get_subscription_count() == 0 or robot.results.get_subscription_count() == 0:
                if time.monotonic() >= startup_deadline:
                    raise RuntimeError("DDS action or result endpoint discovery timed out")
                executor.spin_once(timeout_sec=STEP)
            publisher.publish(write_plan(scenario.plan, sim.world.frame, driver.get_clock().now().to_msg()))
            deadline = time.monotonic() + scenario.max_ticks * STEP + 10
            while len(received) < expected_count:
                if time.monotonic() >= deadline:
                    raise RuntimeError("timed out waiting for terminal results on ROS")
                executor.spin_once(timeout_sec=STEP)
            indices = [msg.action_index for msg in received]
            if indices != list(range(expected_count)) or any(
                msg.robot_name != scenario.plan.robot or
                msg.action_type != scenario.plan.actions[msg.action_index].kind
                for msg in received
            ):
                raise RuntimeError("terminal results did not preserve action identity and order")
        finally:
            executor.shutdown()
            driver.destroy_node()
            robot.destroy_node()
    finally:
        rclpy.try_shutdown()

    terminal = next(
        (msg for msg in received if msg.status != ActionResultMsg.STATUS_SUCCESS), received[-1]
    )
    expected = scenario.data["expected"]
    passed = (terminal.status, terminal.detail) == (expected["terminal_status"], expected["reason"])
    return {
        "scenario_outcome": "PASS" if passed else "FAIL",
        "mission_completion_success": all(msg.status == ActionResultMsg.STATUS_SUCCESS for msg in received),
        "terminal_status": terminal.status,
        "reason": terminal.detail,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("--output", type=Path, default=Path("/home/spark/output"))
    parser.add_argument("--root", type=Path, default=Path.cwd())
    options = parser.parse_args(argv)
    try:
        scenario = load_scenario(options.scenario)
        recorder = RunRecorder(options.output, options.root, scenario)
    except (InputError, OSError) as error:
        parser.error(str(error))
    sim = Simulation(scenario.world, scenario.events)
    recorder.pose(sim)
    os.environ["ROS_LOG_DIR"] = str(recorder.directory / "logs")
    try:
        outcome = run(scenario, sim, recorder.pose)
    except (Exception, KeyboardInterrupt) as error:
        sim.cancel("scenario_interrupted")
        outcome = {"scenario_outcome": "ERROR", "reason": str(error) or type(error).__name__,
                   "mission_completion_success": False, "terminal_status": None}
    recorder.close(sim, outcome)
    print(f"{outcome['scenario_outcome']} ({outcome['reason']}): {recorder.directory}", flush=True)
    return {"PASS": 0, "FAIL": 1, "ERROR": 2}[outcome["scenario_outcome"]]
