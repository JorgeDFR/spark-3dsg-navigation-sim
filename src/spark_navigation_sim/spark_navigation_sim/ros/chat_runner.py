"""Run a chat session alongside an idle-by-default RViz simulator."""

import argparse
import json
import logging
import os
import signal
import socket
import subprocess
import warnings
from contextlib import contextmanager
from itertools import chain
from math import isfinite
from pathlib import Path
from select import select
from tempfile import TemporaryDirectory

import rclpy
import spark_dsg
from neo4j.warnings import Neo4jWarning
from omniplanner_msgs.msg import RegionPlanStatus
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from ..adapters.dcist_messages import read_plan
from ..domain.motion import STEP
from ..io.chat_goals import PlanApproval, validated_goal
from ..io.diagnostics import export_diagnostics
from ..io.heracles_manipulation import manipulation_writer
from ..io.results import RunRecorder
from ..io.scenario_schema import PATH_FOLLOWERS, SIMULATORS, InputError, load_scenario
from .executor_node import ExecutorNode
from .plan_output import action_target
from .planner_runner import heracles_session, planner_session, receive_snapshot, sync_heracles, validate_plan
from .processes import stop
from .scenario_runner import interrupt, new_simulation, require_physics, simulation_session
from .visualization import add_arguments, visualized

MAX_MESSAGE = 65536
BOX_EDGES = (
    (0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
    (0, 4), (1, 5), (2, 6), (3, 7),
)
GOAL_LAYERS = {"object": "OBJECTS", "place": "MESH_PLACES", "region": "ROOMS"}
ACTION_LABELS = {"FOLLOW": "Navigate", "GAZE": "Inspect", "PICK": "Pick up", "PLACE": "Place"}


def layer_nodes(graph, name):
    return ({node.id.str(True).lower(): node for node in graph.get_layer(name).nodes}
            if graph.has_layer(name) else {})


def highlight_boxes(graph, symbols):
    if (not isinstance(symbols, list) or len(symbols) > 30
            or any(not isinstance(symbol, str) for symbol in symbols)):
        raise InputError("Provide a list of up to 30 object node symbols")
    # Layer iterators return borrowed nodes. Keep the graph alive until their corners are copied.
    objects = layer_nodes(graph, "OBJECTS")
    boxes = {}
    for symbol in dict.fromkeys(value.lower() for value in symbols):
        node = objects.get(symbol)
        if node is None:
            raise InputError(f"{symbol!r} is absent from the current object layer")
        box = node.attributes.bounding_box
        if not box.is_valid():
            raise InputError(f"{symbol} has no valid scene graph bounding box")
        corners = [tuple(map(float, corner)) for corner in box.corners()]
        if not all(map(isfinite, chain.from_iterable(corners))):
            raise InputError(f"{symbol} has no valid scene graph bounding box")
        boxes[symbol] = [corners[i] for edge in BOX_EDGES for i in edge]
    return boxes


def validate_preview(plan):
    for action in plan.actions:
        if action.kind == "FOLLOW":
            valid = bool(action.points)
        else:
            valid = (action.kind in ("GAZE", "PICK", "PLACE")
                     and action.target is not None and action.robot_point is not None
                     and all(map(isfinite, (*action.target, *action.robot_point))))
        if action.invalid or not valid:
            raise InputError(f"OmniPlanner returned an unsupported or invalid {action.kind} action")


class ChatSession:
    def __init__(self, scenario, robot, driver, executor, viewer, recorder, topic, check_graph):
        self.scenario = scenario
        self.robot = robot
        self.driver = driver
        self.executor = executor
        self.viewer = viewer
        self.recorder = recorder
        self.topic = topic
        self.check_graph = check_graph
        self.approval = PlanApproval()
        self.outcome = {
            "scenario_outcome": "STOPPED",
            "mission_completion_success": False,
            "terminal_status": None,
            "reason": "no_approved_plan",
        }

    def status(self, message):
        if self.viewer is not None:
            self.viewer.status.publish(String(data=message))

    def check(self):
        self.check_graph()
        if self.viewer is not None and not self.viewer.is_open():
            raise EOFError("RViz closed")

    def graph(self, *, refresh=False):
        if refresh:
            payload = sync_heracles(self.driver, self.executor, self.topic, self.robot.map, self.check, "refresh")
        else:
            payload = receive_snapshot(self.driver, self.executor, self.topic, self.robot.map, self.check)
        return spark_dsg.DynamicSceneGraph.from_binary(payload)

    def propose(self, request, planner):
        self.approval.require_idle()
        graph = self.graph()
        symbols = {kind: set(layer_nodes(graph, layer)) for kind, layer in GOAL_LAYERS.items()}
        if self.robot.sim.held_object:
            symbols["object"].add(self.robot.sim.held_object)
        goal = validated_goal(request.get("goal"), symbols)

        plans, statuses, _, wait, _, timing, request_goal = planner
        plans.clear()
        statuses.clear()
        self.status("Compiling chat goal")
        request_goal(goal)

        def terminal():
            return next((status for status in statuses
                         if status.robot_id == self.robot.sim.world.robot.name and not status.plan_id), None)

        # A timeout ends the session so a late plan cannot satisfy a subsequent request.
        wait(lambda: plans or terminal() is not None, 80, "chat plan compilation")
        if not plans:
            status = terminal()
            timing(None, status.status)
            self.status("Waiting for chat")
            if status.status == RegionPlanStatus.SATISFIED:
                return {"goal": goal, "message": "The goal is already satisfied."}
            return {"goal": goal, "message": f"No candidate ({status.status}). {status.reason}"[:4000]}

        command = plans[0].command
        timing(command.plan_id, "planned")
        try:
            validate_plan(command, self.robot.sim.world.robot.name)
        except RuntimeError as error:
            raise InputError(str(error)) from error
        plan = read_plan(command, self.robot.map)
        validate_preview(plan)
        match goal[1:-1].split():
            case ["holding", obj]:
                headline = f"Pick up {obj.upper()}"
            case ["object-in-place", obj, place]:
                headline = f"Place {obj.upper()} at {place.upper()}"
            case ["at-place", place]:
                headline = f"Go to waypoint {place.upper()}"
            case _:
                headline = goal
        lines = [headline]
        for i, action in enumerate(plan.actions[:100], start=1):
            lines.append(f"{i}. {ACTION_LABELS[action.kind]} · {action_target(action)}")
        if len(plan.actions) > 100:
            lines.append("See RViz for the full plan preview.")
        self.approval.stage(plan)
        self.recorder.update_metadata(last_proposed_goal=goal)
        if self.robot.action_display is not None:
            self.robot.action_display.show_preview(plan)
        self.status("Candidate plan awaiting terminal approval")
        return {
            "message": f"Candidate staged for terminal review: {goal}",
            "preview": "\n".join(lines),
            "plan_id": plan.plan_id,
        }

    def execute(self, plan):
        sim = self.robot.sim
        result_offset = len(sim.results)
        self.recorder.resolved_plan(plan)
        self.robot.max_ticks = sim.tick + self.scenario.max_ticks
        if self.viewer is not None:
            self.viewer.state = "running"
        self.status("Simulation running")
        self.robot.execute(plan)
        try:
            while sim.active is not None:
                self.check()
                if self.viewer is not None and self.viewer.stopped:
                    sim.cancel("simulation_stopped")
                    self.robot.publish_results()
                    break
                self.executor.spin_once(timeout_sec=STEP)
        finally:
            if self.viewer is not None:
                self.viewer.stopped = False
                self.viewer.state = "chat"
            self.robot.max_ticks = None
            if sim.active is not None:
                sim.cancel("chat_session_closed")
                self.robot.publish_results()
            if self.robot.action_display is not None:
                self.robot.action_display.reset()
            results = sim.results[result_offset:]
            failure = next((item for item in results if item.status != "SUCCESS"), None)
            success = bool(results) and failure is None
            self.outcome = {
                "scenario_outcome": "PASS" if success else "FAIL",
                "mission_completion_success": success,
                "terminal_status": (failure or results[-1]).status if results else None,
                "reason": (failure or results[-1]).detail if results else "plan_not_started",
            }
            self.status("Waiting for chat")

        if any(item.kind in ("PICK", "PLACE") for item in plan.actions):
            self.graph(refresh=True)
            if self.robot.action_display is not None:
                self.robot.action_display.highlight({})
        status = self.outcome["terminal_status"] or "STOPPED"
        detail = self.outcome["reason"].replace("_", " ")
        summary = f"{status} · {detail}."
        if sim.held_object:
            summary += f" {sim.world.robot.name} is holding {sim.held_object.upper()}."
        return {"message": f"Plan {plan.plan_id} {status}: {self.outcome['reason']}", "summary": summary}

    def handle(self, request, planner):
        if not isinstance(request, dict):
            raise InputError("Expected a chat request object")
        operation = request.get("operation")
        if operation == "propose":
            return self.propose(request, planner)
        if operation == "highlight":
            if self.robot.action_display is None:
                raise InputError("Open RViz to highlight scene objects")
            boxes = highlight_boxes(self.graph(), request.get("symbols"))
            self.robot.action_display.highlight(boxes)
            return {"message": "Highlighted " + ", ".join(boxes) if boxes else "Cleared object highlights"}
        if operation in ("accept", "reject"):
            plan = self.approval.take(request.get("plan_id"))
            if operation == "accept":
                return self.execute(plan)
            if self.robot.action_display is not None:
                self.robot.action_display.reset()
            self.status("Waiting for chat")
            return {"message": "Candidate plan rejected."}
        raise InputError("Unknown chat operation")

    def serve(self, channel, process, planner):
        with channel.makefile("rwb") as stream:
            while process.poll() is None:
                self.check()
                self.executor.spin_once(timeout_sec=STEP)
                if not select([channel], [], [], 0)[0]:
                    continue
                request = stream.readline(MAX_MESSAGE)
                if not request:
                    return
                if not request.endswith(b"\n"):
                    raise ValueError("Invalid chat message frame")
                try:
                    reply = self.handle(json.loads(request), planner)
                except (InputError, json.JSONDecodeError) as error:
                    self.status("Candidate plan awaiting terminal approval" if self.approval.pending is not None
                                else "Waiting for chat")
                    reply = {"message": str(error)}
                stream.write(json.dumps(reply).encode() + b"\n")
                stream.flush()


@contextmanager
def database_diagnostics(path):
    logger = logging.getLogger("neo4j")
    propagate = logger.propagate
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", category=Neo4jWarning)
        handler = logging.FileHandler(path, encoding="utf-8")
        logger.addHandler(handler)
        logger.propagate = False
        try:
            yield
        finally:
            logger.propagate = propagate
            logger.removeHandler(handler)
            handler.close()


@contextmanager
def chat_client(command, credentials, log_path):
    receiver, sender = socket.socketpair()
    with receiver, sender, log_path.open("w", encoding="utf-8") as log:
        pythonpath = os.pathsep.join((
            "/opt/heracles-agents/src", "/opt/heracles", "/opt/heracles-python",
            "/opt/spark_graph_ws/install/lib/python3.12/site-packages",
        ))
        process = subprocess.Popen([
            *command, "--fd", str(sender.fileno()),
        ], pass_fds=(sender.fileno(),), start_new_session=True, stderr=log,
            env={**os.environ, **credentials, "PYTHONPATH": pythonpath})
        sender.close()
        try:
            yield receiver, process
        finally:
            stop(process)


def run(scenario, options, command, credentials):
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    robot = driver = None
    try:
        sim = new_simulation(scenario)
        with TemporaryDirectory(prefix="chat-") as temp:
            scratch = Path(temp)
            recorder = RunRecorder(options.output, Path.cwd(), scenario, scratch=scratch, chat=True)
            session_outcome = {
                "scenario_outcome": "ERROR", "mission_completion_success": False,
                "terminal_status": None, "reason": "chat_startup_failed",
            }
            recorder.pose(sim)
            try:
                robot = ExecutorNode(sim, record_pose=recorder.pose, accept_commands=False)
                driver = Node("chat", namespace=robot.get_namespace())
                executor.add_node(robot)
                executor.add_node(driver)
                with (
                    database_diagnostics(scratch / "logs" / "neo4j.log"),
                    heracles_session(scenario, recorder.directory, lambda: None,
                                      logs=scratch / "logs", chat=True) as (topic, check_graph),
                    simulation_session(scenario, sim, driver, executor, recorder.directory, scratch, check_graph),
                ):
                    graph_id = topic.rsplit("graph_", 1)[-1]
                    recorder.update_metadata(heracles_topic=topic, heracles_run_id=graph_id,
                                             manipulation_graph="write_back")
                    receive_snapshot(driver, executor, topic, robot.map, check_graph)
                    with visualized(scenario, options, driver, executor, robot, graph_topic=topic, chat=True) as viewer:
                        session = ChatSession(scenario, robot, driver, executor, viewer, recorder, topic, check_graph)
                        try:
                            with planner_session(scenario, driver, executor, recorder, session.check,
                                                 topic, chat=True, held_object=lambda: sim.held_object) as planner:
                                with manipulation_writer(scenario.graph, scenario.world.robot.name) as writer:
                                    sim.commit_manipulation = writer
                                    try:
                                        with chat_client(command, credentials, scratch / "logs" / "chat.log") as (
                                            channel, process,
                                        ):
                                            session.serve(channel, process, planner)
                                            if process.wait(timeout=3) != 0:
                                                raise RuntimeError("Chat exited with an error")
                                    finally:
                                        sim.commit_manipulation = None
                        except (EOFError, KeyboardInterrupt):
                            pass
                        session_outcome = session.outcome
            except Exception as error:
                session_outcome["reason"] = str(error)
                raise
            finally:
                recorder.close(sim, session_outcome)
                export_diagnostics(scratch, options.output, "runs", recorder.directory.name)
                print(f"Chat results: {recorder.directory}", flush=True)
    finally:
        executor.shutdown()
        if driver is not None:
            driver.destroy_node()
        if robot is not None:
            robot.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path, help="scenario YAML providing scene and initial state")
    parser.add_argument("--simulator", choices=SIMULATORS, default="minimalist")
    parser.add_argument("--path-follower", choices=PATH_FOLLOWERS)
    parser.add_argument("--smoothness", type=float)
    parser.add_argument("--agent-config", type=Path, default=Path("config/chat/agent_config.yaml"))
    parser.add_argument("--output", type=Path, default=Path("/home/spark/output"))
    add_arguments(parser)
    options = parser.parse_args(argv)
    key = "OPENROUTER_API_KEY"
    api_key = os.environ.pop(key, "").strip()
    if not api_key:
        parser.error("Set OPENROUTER_API_KEY in the environment or the Compose .env file")
    credentials = {key: api_key}
    if not options.agent_config.is_file():
        parser.error(f"Agent configuration file does not exist: {options.agent_config}")
    if not os.environ.get("DISPLAY"):
        parser.error("Chat requires DISPLAY and a readable Xauthority file for RViz")
    if not os.environ.get("HERACLES_NEO4J_URI"):
        parser.error("Use make chat to start the chat services")
    try:
        scenario = load_scenario(
            options.scene, visualization="rviz", simulator=options.simulator, chat=True,
            path_follower=options.path_follower, smoothness=options.smoothness,
        )
        if scenario.settings.simulator == "physics":
            require_physics("make build-chat SIMULATOR=physics")
    except (InputError, OSError) as error:
        parser.error(str(error))
    command = [
        "/opt/chat-env/bin/python", str(Path("scripts/python/chat.py").resolve()),
        "--agent-config", str(options.agent_config.resolve()),
        "--scene", scenario.data["scenario_id"], "--robot", scenario.world.robot.name,
    ]
    handlers = {sig: signal.signal(sig, interrupt) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        run(scenario, options, command, credentials)
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception:
        print("Chat session failed. See the run results for details.", flush=True)
        return 2
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    raise SystemExit(main())
