"""Run one headless attempt or an interactive RViz session."""

import argparse
import os
import signal
import time
from contextlib import nullcontext
from dataclasses import replace
from math import dist
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from robot_executor_msgs.msg import ActionResultMsg, ActionSequenceMsg

from ..adapters.dcist_messages import read_plan, write_plan
from ..domain.motion import STEP, Simulation
from ..io.diagnostics import export_diagnostics, show_log_tails
from ..io.results import RunRecorder
from ..io.scenario_schema import SIMULATORS, VISUALIZATIONS, InputError, load_scenario
from .plan_output import show_outcome
from .executor_node import RESULT_QOS, ExecutorNode
from .visualization import add_arguments, visualized


def new_simulation(scenario):
    backend = Simulation
    if scenario.settings.simulator == "physics":
        from ..physics.simulation import GazeboSimulation

        backend = GazeboSimulation
    return backend(scenario.world, scenario.events)


def run_mission(scenario, robot, node, executor, publisher, recorder, viewer, check_running, graph_topic):
    if scenario.data.get("replanning", False):
        from .repair_runner import run_repair_mission

        return run_repair_mission(scenario, robot, node, publisher, recorder, check_running, graph_topic, executor)
    received = []
    desired_id = None
    sim = robot.sim

    def on_result(msg):
        if msg.plan_id == desired_id:
            received.append(msg)

    results = node.create_subscription(
        ActionResultMsg, f"{node.get_namespace()}/nav_executor/action_result", on_result, RESULT_QOS,
    )
    startup_deadline = time.monotonic() + 10
    while not publisher.get_subscription_count() or not results.get_publisher_count():
        check_running()
        if time.monotonic() >= startup_deadline:
            raise RuntimeError("DDS action or result endpoint discovery timed out")
        executor.spin_once(timeout_sec=STEP)

    if scenario.plan is None:
        from .planner_runner import compile_plan

        command = compile_plan(scenario, node, executor, recorder, check_running, graph_topic)
        if viewer is not None:
            command.plan_id = f"{command.plan_id}-{uuid4().hex}"
        plan = read_plan(command, sim.world.frame)
        recorder.resolved_plan(plan)
    else:
        plan = scenario.plan
        command = write_plan(plan, sim.world.frame, node.get_clock().now().to_msg())

    check_running()
    recorder.start_position_error = dist(sim.world.robot.initial, sim.point)
    desired_id = plan.plan_id
    robot.expected_plan_id = desired_id
    robot.accept_commands = True
    publisher.publish(command)
    wall_budget = scenario.max_ticks * STEP
    if scenario.settings.simulator == "physics":
        wall_budget *= 3  # Allow for a CPU host running below real time.
    deadline = time.monotonic() + wall_budget + 10
    while len(received) < len(plan.actions):
        check_running()
        if time.monotonic() >= deadline:
            raise RuntimeError("timed out waiting for terminal results on ROS")
        executor.spin_once(timeout_sec=STEP)
    if [msg.action_index for msg in received] != list(range(len(plan.actions))) or any(
        msg.robot_name != plan.robot or msg.action_type != action.kind for msg, action in zip(received, plan.actions)
    ):
        raise RuntimeError("terminal results did not preserve action identity and order")

    terminal = next((msg for msg in received if msg.status != ActionResultMsg.STATUS_SUCCESS), received[-1])
    success = all(msg.status == ActionResultMsg.STATUS_SUCCESS for msg in received)
    expected = scenario.data.get("expected")
    passed = success if expected is None else (
        terminal.status, terminal.detail
    ) == (expected["terminal_status"], expected["reason"])
    return {
        "scenario_outcome": "PASS" if passed else "FAIL",
        "mission_completion_success": success,
        "terminal_status": terminal.status,
        "reason": terminal.detail,
    }


def run_attempt(scenario, robot, executor, publisher, options, viewer):
    with TemporaryDirectory(prefix="attempt-") as temporary:
        return record_attempt(scenario, robot, executor, publisher, options, viewer, Path(temporary))


def record_attempt(scenario, robot, executor, publisher, options, viewer, scratch):
    if viewer is not None and scenario.plan is not None:
        plan = replace(scenario.plan, plan_id=f"{scenario.plan.plan_id}-{uuid4().hex}")
        scenario = replace(scenario, plan=plan, actions_data={**scenario.actions_data, "plan_id": plan.plan_id})
    sim = new_simulation(scenario)
    recorder = RunRecorder(options.output, options.root, scenario, scratch=scratch)
    recorder.pose(sim)
    node = None
    stop_error = None

    def check_running():
        if viewer is not None:
            viewer.check_running()

    try:
        robot.prepare_attempt(sim, recorder.pose)
        node = Node("scenario_attempt", namespace=robot.get_namespace())
        executor.add_node(node)
        physics_session = nullcontext()
        if scenario.settings.simulator == "physics":
            from ..physics.gazebo import gazebo_session

            physics_session = gazebo_session(
                sim, node, executor, recorder.directory, scratch, check_running,
            )
        graph_session = nullcontext((None, check_running))
        if scenario.goal is not None:
            from .planner_runner import heracles_session

            graph_session = heracles_session(
                scenario, recorder.directory, check_running, logs=scratch / "logs",
            )
        with physics_session, graph_session as (graph_topic, check_mission):
            if graph_topic is not None:
                graph_id = graph_topic.rsplit("graph_", 1)[-1]
                recorder.update_metadata(heracles_topic=graph_topic, heracles_run_id=graph_id)
                print(f"Heracles graph: {graph_topic}", flush=True)
            try:
                outcome = run_mission(
                    scenario, robot, node, executor, publisher, recorder, viewer, check_mission, graph_topic,
                )
            finally:
                robot.accept_commands = False
    except (Exception, KeyboardInterrupt) as error:
        interrupted = isinstance(error, KeyboardInterrupt)
        if interrupted:
            stop_error = error
        reason = "interrupted" if interrupted else str(error)
        sim.cancel(reason)
        robot.publish_results()
        outcome = {
            "scenario_outcome": "ERROR", "reason": reason,
            "mission_completion_success": False,
            "terminal_status": "PREEMPTED" if any(result.detail == reason and result.status == "PREEMPTED"
                                                 for result in sim.results) else None,
        }
    finally:
        robot.accept_commands = False
        robot.expected_plan_id = None
        robot.record_pose = None
        if node is not None:
            executor.remove_node(node)
            node.destroy_node()
    recorder.close(sim, outcome)
    show_outcome(outcome, recorder.directory)
    if outcome["scenario_outcome"] != "PASS":
        show_log_tails(scratch)
    export_diagnostics(scratch, options.output, "runs", recorder.directory.name)
    if stop_error is not None:
        raise stop_error
    return outcome


def run(scenario, options):
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    robot = driver = None
    try:
        robot = ExecutorNode(new_simulation(scenario), scenario.max_ticks, accept_commands=False, report_progress=True)
        namespace = robot.get_namespace()
        driver = Node("scenario_driver", namespace=namespace)
        executor.add_node(robot)
        executor.add_node(driver)
        publisher = driver.create_publisher(ActionSequenceMsg, f"{namespace}/nav_executor/action_sequence", 10)
        with visualized(scenario, options, driver, executor, robot) as viewer:
            if viewer is None:
                outcome = run_attempt(scenario, robot, executor, publisher, options, viewer)
            else:
                outcome = None
                while viewer.wait_for_attempt(executor):
                    outcome = run_attempt(scenario, robot, executor, publisher, options, viewer)
                    viewer.finish(outcome)
        return {"PASS": 0, "FAIL": 1, "ERROR": 2}[outcome["scenario_outcome"]] if outcome is not None else 0
    finally:
        executor.shutdown()
        if driver is not None:
            driver.destroy_node()
        if robot is not None:
            robot.destroy_node()
        rclpy.try_shutdown()


def interrupt(_signum, _frame):
    # Allow the component context managers and artifact recorder to finish cleanup.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("--output", type=Path, default=Path("/home/spark/output"))
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--visualization", choices=VISUALIZATIONS)
    parser.add_argument("--simulator", choices=SIMULATORS)
    add_arguments(parser)
    options = parser.parse_args(argv)
    options.output = options.output.resolve()
    try:
        scenario = load_scenario(
            options.scenario, visualization=options.visualization, simulator=options.simulator,
        )
        if scenario.goal is not None and not os.environ.get("HERACLES_NEO4J_URI"):
            raise InputError("Use make run to start the Neo4j service required for PDDL scenarios")
        if scenario.settings.simulator == "physics":
            try:
                get_package_prefix("gz_ros2_control")
            except PackageNotFoundError as error:
                raise InputError("Physics requires the Gazebo image (PROFILE=full)") from error
        if scenario.settings.visualization == "rviz" and not os.environ.get("DISPLAY"):
            raise InputError(
                "RViz requires an X11 display and readable Xauthority file. "
                "Configure DISPLAY and XAUTHORITY or run with VISUALIZATION=none (--visualization none)."
            )
    except (InputError, OSError) as error:
        parser.error(str(error))

    handlers = {sig: signal.signal(sig, interrupt) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        return run(scenario, options)
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print(f"ERROR ({error})", flush=True)
        return 2
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    raise SystemExit(main())
