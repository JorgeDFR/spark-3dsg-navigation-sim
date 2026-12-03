"""Run one headless attempt or an interactive RViz session."""

import argparse
import os
import signal
import time
from contextlib import contextmanager, nullcontext
from dataclasses import replace
from math import dist
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4

import rclpy
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from robot_executor_msgs.msg import ActionResultMsg, ActionSequenceMsg

from ..adapters.dcist_messages import read_plan, write_plan
from ..domain.motion import STEP, Simulation
from ..io.diagnostics import export_diagnostics, show_log_tails
from ..io.results import RunRecorder
from ..io.scenario_schema import PATH_FOLLOWERS, SIMULATORS, VISUALIZATIONS, InputError, load_scenario
from ..physics.limits import DEFAULT_PHYSICS_CONFIG, load_physics_limits
from .plan_output import show_outcome
from .executor_node import RESULT_QOS, ExecutorNode
from .visualization import AttemptStopped, add_arguments, visualized


def new_simulation(scenario, speed_limits=None):
    if scenario.settings.simulator == "physics":
        from ..physics.simulation import GazeboSimulation

        return GazeboSimulation(scenario.world, scenario.events, smoothness=scenario.settings.smoothness,
                                path_follower=scenario.settings.path_follower, speed_limits=speed_limits)
    return Simulation(scenario.world, scenario.events, path_follower=scenario.settings.path_follower,
                      smoothness=scenario.settings.smoothness)


def simulation_session(scenario, sim, driver, executor, output, scratch, check_running):
    if scenario.settings.simulator == "physics":
        from ..physics.gazebo import gazebo_session

        return gazebo_session(sim, driver, executor, output, scratch, check_running)
    return nullcontext()


def require_physics(build_command):
    try:
        get_package_prefix("gz_ros2_control")
    except PackageNotFoundError as error:
        raise InputError(f"Physics requires the Gazebo image. Run {build_command}.") from error


@contextmanager
def scenario_graph(scenario, options):
    if scenario.goal is None:
        yield None, lambda: None
        return

    from .planner_runner import heracles_session

    with TemporaryDirectory(prefix="graph-") as temporary:
        directory = Path(temporary)
        logs = directory / "logs"
        logs.mkdir()
        (directory / "resolved_scenario.yaml").write_text(yaml.safe_dump(scenario.data))
        try:
            with heracles_session(scenario, directory, lambda: None, logs=logs) as (topic, check):
                print(f"Heracles graph: {topic}", flush=True)
                yield topic, check
        except Exception:
            show_log_tails(directory)
            raise
        finally:
            export_diagnostics(directory, options.output, "graphs", directory.name)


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


def run_attempt(scenario, robot, executor, publisher, options, viewer, graph, speed_limits, retry=False):
    with TemporaryDirectory(prefix="attempt-") as temporary:
        return record_attempt(scenario, robot, executor, publisher, options, viewer, Path(temporary), graph, speed_limits, retry)


def is_scenario_timeout(outcome):
    return outcome["scenario_outcome"] == "FAIL" and outcome["reason"] == "scenario_timeout"


def record_attempt(scenario, robot, executor, publisher, options, viewer, scratch, graph, speed_limits, retry):
    if viewer is not None and scenario.plan is not None:
        plan = replace(scenario.plan, plan_id=f"{scenario.plan.plan_id}-{uuid4().hex}")
        scenario = replace(scenario, plan=plan, actions_data={**scenario.actions_data, "plan_id": plan.plan_id})
    sim = new_simulation(scenario, speed_limits)
    recorder = RunRecorder(options.output, options.root, scenario, scratch=scratch)
    recorder.pose(sim)
    node = None
    stop_error = None
    graph_topic, check_graph = graph

    def check_running():
        if viewer is not None:
            viewer.check_running()
        check_graph()

    try:
        robot.prepare_attempt(sim, recorder.pose)
        node = Node("scenario_attempt", namespace=robot.get_namespace())
        executor.add_node(node)
        writer = nullcontext()
        if graph_topic is not None:
            graph_id = graph_topic.rsplit("graph_", 1)[-1]
            mode = scenario.data.get("manipulation_graph", "unchanged")
            recorder.update_metadata(heracles_topic=graph_topic, heracles_run_id=graph_id, manipulation_graph=mode)
            if retry:
                from .planner_runner import reset_heracles

                reset_heracles(node, executor, graph_topic, sim.world.frame, check_running)
            if mode == "write_back":
                from ..io.heracles_manipulation import manipulation_writer

                writer = manipulation_writer(scenario.graph, scenario.world.robot.name)
        physics_session = simulation_session(
            scenario, sim, node, executor, recorder.directory, scratch, check_running,
        )
        with physics_session, writer as commit:
            sim.commit_manipulation = commit
            try:
                outcome = run_mission(
                    scenario, robot, node, executor, publisher, recorder, viewer, check_running, graph_topic,
                )
            finally:
                robot.accept_commands = False
                sim.commit_manipulation = None
    except (Exception, KeyboardInterrupt) as error:
        interrupted = isinstance(error, KeyboardInterrupt)
        if interrupted:
            stop_error = error
        reason = "interrupted" if interrupted else str(error)
        sim.cancel(reason)
        robot.publish_results()
        outcome = {
            "scenario_outcome": "STOPPED" if isinstance(error, AttemptStopped) else "ERROR", "reason": reason,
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
    if outcome["scenario_outcome"] in ("FAIL", "ERROR") and not is_scenario_timeout(outcome):
        show_log_tails(scratch)
    export_diagnostics(scratch, options.output, "runs", recorder.directory.name)
    if stop_error is not None:
        raise stop_error
    return outcome


def run(scenario, options):
    speed_limits = None
    if scenario.settings.simulator == "physics":
        path = getattr(options, "physics_config", None) or DEFAULT_PHYSICS_CONFIG
        speed_limits = load_physics_limits(options.root / path)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    robot = driver = None
    try:
        robot = ExecutorNode(new_simulation(scenario, speed_limits), scenario.max_ticks,
                             accept_commands=False, report_progress=True)
        namespace = robot.get_namespace()
        driver = Node("scenario_driver", namespace=namespace)
        executor.add_node(robot)
        executor.add_node(driver)
        publisher = driver.create_publisher(ActionSequenceMsg, f"{namespace}/nav_executor/action_sequence", 10)
        with scenario_graph(scenario, options) as graph:
            topic, check_graph = graph
            if topic is not None and scenario.settings.visualization == "rviz":
                from .planner_runner import receive_snapshot

                receive_snapshot(driver, executor, topic, robot.map, check_graph)
            with visualized(scenario, options, driver, executor, robot, graph_topic=topic) as viewer:
                if viewer is None:
                    outcome = run_attempt(scenario, robot, executor, publisher, options, viewer, graph, speed_limits)
                else:
                    outcome = None
                    while viewer.wait_for_attempt(executor, check_graph):
                        outcome = run_attempt(scenario, robot, executor, publisher, options, viewer, graph, speed_limits,
                                              retry=outcome is not None)
                        viewer.finish(outcome)
        if outcome is None or (viewer is not None and is_scenario_timeout(outcome)):
            return 0
        return {"PASS": 0, "STOPPED": 0, "FAIL": 1, "ERROR": 2}[outcome["scenario_outcome"]]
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
    parser.add_argument("--path-follower", choices=PATH_FOLLOWERS)
    parser.add_argument("--smoothness", type=float)
    parser.add_argument("--physics-config", type=Path, help="Spot speed limits YAML for Gazebo")
    add_arguments(parser)
    options = parser.parse_args(argv)
    options.output = options.output.resolve()
    try:
        scenario = load_scenario(
            options.scenario, visualization=options.visualization, simulator=options.simulator,
            path_follower=options.path_follower, smoothness=options.smoothness,
        )
        if options.physics_config is not None and scenario.settings.simulator != "physics":
            raise InputError("--physics-config requires the physics simulator")
        if scenario.goal is not None and not os.environ.get("HERACLES_NEO4J_URI"):
            raise InputError("Use make run to start the Neo4j service required for PDDL scenarios")
        if scenario.settings.simulator == "physics":
            require_physics("make build PROFILE=full")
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
