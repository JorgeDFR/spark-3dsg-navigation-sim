"""Run the optional RViz viewer and gate dispatch on its startup handshake."""

import os
import subprocess
import sys
import time
from contextlib import contextmanager
from math import isfinite
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4
from xml.etree import ElementTree

import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from ..domain.motion import STEP
from ..io.diagnostics import export_diagnostics, show_log_tails
from ..io.graph_io import load_snapshot
from ..io.scenario_schema import MESH_NAVIGATION, InputError, load_yaml
from .marker_palette import ACTIVE_PATH, CARRIED_OBJECT, INACTIVE_PATH, PATH_OUTLINE, TASK_TARGET, WORLD_OBJECT
from .processes import stop

DEFAULT_HYDRA_CONFIG = Path("config/visualization/hydra_visualizer.yaml")


def add_arguments(parser):
    parser.add_argument("--visualization-timeout", type=float, default=45.0, help="RViz startup timeout in seconds")
    parser.add_argument("--robot-model", choices=("spot", "cylinder"), default="spot", help="robot display in RViz")
    parser.add_argument("--hydra-config", type=Path, default=DEFAULT_HYDRA_CONFIG, help="Hydra visualizer YAML")


def marker(frame, name, index, kind, color):
    msg = Marker(ns=name, id=index, type=kind)
    msg.header.frame_id = frame
    msg.pose.orientation.w = 1.0
    msg.color.r, msg.color.g, msg.color.b, msg.color.a = color
    return msg


def point(xyz):
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


def launch_hydra(profile, name, namespace, directory, processes, remaps=()):
    config_path = directory / f"{name}.yaml"
    config_path.write_text(yaml.safe_dump(profile, sort_keys=False))
    with (directory / f"{name}.log").open("w") as log:
        processes.append(subprocess.Popen([
            "ros2", "run", "hydra_visualizer", "hydra_visualizer_node",
            "--config-utilities-file", str(config_path), "--ros-args",
            "-r", f"__ns:={namespace}", "-r", f"__node:={name}", *remaps,
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            env={**os.environ, "ROS_LOG_DIR": str(directory)}))


def start_scene_visualizer(profile_path, graph_path, graph, frame, namespace, directory, driver, processes, qos,
                           *, graph_topic=None, world_data=None):
    profile = load_yaml(profile_path)
    plugins = profile.get("plugins", {})
    if not isinstance(plugins, dict) or any(not isinstance(plugin, dict) for plugin in plugins.values()):
        raise InputError(f"{profile_path}: plugins must map names to plugin configs")

    if not graph_topic and world_data and world_data["navigation"]["source"] == MESH_NAVIGATION:
        world_path = directory / "resolved_world.yaml"
        world_path.write_text(yaml.safe_dump(world_data), encoding="utf-8")
        graph_topic = f"{namespace}/mesh_navigation_{uuid4().hex}"
        with (directory / "mesh_navigation.log").open("w") as log:
            processes.append(subprocess.Popen([
                sys.executable, "-m", "spark_navigation_sim.ros.graph_publisher_node",
                "publish", str(graph_path), "--world", str(world_path), "--frame", frame, "--topic", graph_topic,
            ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True, cwd=directory))

    file_source = {"type": "GraphFromFile", "frame_id": frame, "filepath": str(graph_path.resolve())}
    name = "hydra_visualizer"
    file_mesh_name = "hydra_scene_mesh" if graph_topic else name
    mesh_plugins = {key: value for key, value in plugins.items() if value.get("type") == "MeshPlugin"}
    semantic_topic = f"{namespace}/{name}/graph"
    displays = [display("Semantic scene graph", "MarkerArray", semantic_topic)]
    messages = {semantic_topic: MarkerArray}
    if mesh_plugins and graph.has_mesh() and graph.mesh.num_faces():
        from kimera_pgmo_msgs.msg import Mesh

        for plugin_name in mesh_plugins:
            mesh_topic = f"{namespace}/{file_mesh_name}/{plugin_name}"
            mesh_display = display("Scene mesh", "Marker", mesh_topic)
            mesh_display.update({
                "Class": "kimera_pgmo_rviz/MeshDisplay", "Cull Backfaces": True,
                "Enable Lighting": True,
                "Toggle Visibility All": True,
            })
            displays.insert(0, mesh_display)
            messages[mesh_topic] = Mesh

    received = set()

    def record_message(topic):
        def callback(_msg):
            received.add(topic)

        return callback

    for topic, msg_type in messages.items():
        driver.create_subscription(msg_type, topic, record_message(topic), qos, raw=True)

    if graph_topic:
        profile["graph"] = {"type": "GraphFromRos"}
        profile["plugins"] = {key: value for key, value in plugins.items() if key not in mesh_plugins}
        launch_hydra(profile, name, namespace, directory, processes, ("-r", f"~/dsg:={graph_topic}"))
        if len(messages) > 1:
            # Keep the capture and its mesh coloring on the independent mesh display.
            mesh_profile = {**profile, "graph": file_source, "plugins": mesh_plugins, "renderer": {}}
            launch_hydra(mesh_profile, file_mesh_name, namespace, directory, processes)
    else:
        profile["graph"] = file_source
        launch_hydra(profile, name, namespace, directory, processes)
    return displays, messages.keys(), received


class AttemptStopped(RuntimeError):
    """The user stopped the attempt or closed RViz."""


class RunControl:
    def __init__(self, driver, rviz_name, qos):
        self.rviz = None
        self.ready = False
        self.started = False
        self.stopped = False
        self.state = "initializing"
        prefix = f"/{rviz_name}"
        driver.create_subscription(Empty, f"{prefix}/ready", self.on_ready, qos)
        driver.create_subscription(Empty, f"{prefix}/start", self.on_start, 1)
        driver.create_subscription(Empty, f"{prefix}/stop", self.on_stop, 1)
        driver.create_subscription(Empty, f"{prefix}/retry", self.on_retry, 1)
        self.status = driver.create_publisher(String, f"{prefix}/status", qos)

    def on_ready(self, _msg):
        self.ready = True

    def on_start(self, _msg):
        if self.state == "idle":
            self.started = True

    def on_retry(self, _msg):
        if self.state == "finished":
            self.started = True

    def on_stop(self, _msg):
        if self.state == "running":
            self.stopped = True

    def is_open(self):
        return self.rviz.poll() is None

    def wait_for_attempt(self, executor, check_graph):
        while self.is_open():
            check_graph()
            if self.started:
                self.started = False
                self.stopped = False
                self.state = "running"
                self.status.publish(String(data="Simulation running"))
                return True
            executor.spin_once(timeout_sec=STEP)
        return False

    def finish(self, outcome):
        self.state = "finished"
        result = f"{outcome['scenario_outcome']} ({outcome['reason']})"
        self.status.publish(String(data=f"Run finished: {result}"))

    def check_running(self):
        if self.stopped or not self.is_open():
            reason = "simulation_stopped" if self.stopped else "rviz_closed"
            raise AttemptStopped(reason)


class ActionDisplay:
    def __init__(self, node, topic, robot, status):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(MarkerArray, topic, qos)
        self.robot = robot
        self.plan = None
        self.status = status
        self.active_kind = None
        self.preview = False
        self.highlights = {}

    def reset(self):
        self.preview = False
        self.plan = None
        self.active_kind = None
        self.update()

    def show_preview(self, plan):
        self.preview = True
        self.plan = plan
        self.update()

    def highlight(self, boxes):
        self.highlights = boxes
        self.update()

    def update(self, plan=None):
        if plan is not None:
            self.preview = False
            self.plan = plan
        sim = self.robot.sim
        frame = sim.world.frame
        active = sim.active.actions[sim.index] if sim.active is not None else None
        kind = active.kind if active is not None else None
        if kind != self.active_kind:
            self.active_kind = kind
            label = {"GAZE": "Inspect", "FOLLOW": "Navigate", "PICK": "Pick", "PLACE": "Place"}.get(kind, kind)
            if label:
                self.status.publish(String(data=f"Current action: {label}"))

        markers = [Marker(action=Marker.DELETEALL)]
        markers[0].header.frame_id = frame
        if self.plan is not None:
            for index, action in enumerate(self.plan.actions):
                if self.preview and action.kind in TASK_TARGET:
                    target = marker(frame, "planned task targets", index, Marker.TEXT_VIEW_FACING,
                                    TASK_TARGET[action.kind])
                    x, y, z = action.target
                    target.pose.position = point((x, y, z + 0.3))
                    target.scale.z = 0.22
                    target.text = f"{index + 1}. {action.kind} {action.object_id}"
                    markers.append(target)
                if action.kind != "FOLLOW" or not action.points:
                    continue
                current = action is active
                lift = 0.13 if current else 0.09
                points = [(x, y, z + lift) for x, y, z in sim.follow_path(action, current=current)]
                points = [xyz for xyz in points if all(map(isfinite, xyz))]
                color = ACTIVE_PATH if current else INACTIVE_PATH
                width = 0.10 if current else 0.065
                if len(points) > 1:
                    outline = marker(frame, "path outlines", index, Marker.LINE_STRIP, PATH_OUTLINE)
                    outline.scale.x = width + 0.05
                    outline.points = [point((x, y, z - 0.015)) for x, y, z in points]
                    markers.append(outline)
                shape = marker(frame, "planned paths", index,
                               Marker.LINE_STRIP if len(points) > 1 else Marker.SPHERE_LIST, color)
                shape.scale.x = shape.scale.y = shape.scale.z = width
                shape.points = [point(xyz) for xyz in points]
                markers.append(shape)

        objects = dict(sim.objects)
        if sim.held_object is not None:
            objects[sim.held_object] = sim.held_object_position
        for index, (object_id, xyz) in enumerate(objects.items()):
            color = CARRIED_OBJECT if object_id == sim.held_object else WORLD_OBJECT
            obj = marker(frame, "simulated objects", index, Marker.CUBE, color)
            obj.pose.position = point(xyz)
            obj.scale.x = obj.scale.y = obj.scale.z = 0.10
            markers.append(obj)
        if active is not None and active.kind in TASK_TARGET:
            xyz = objects.get(active.object_id, active.target) if active.kind != "PLACE" else active.target
            if xyz is not None and all(map(isfinite, xyz)):
                half = 0.10
                corners = [(xyz[0] + x, xyz[1] + y, xyz[2] + z)
                           for x in (-half, half) for y in (-half, half) for z in (-half, half)]
                box = marker(frame, "active task target", 0, Marker.LINE_LIST, TASK_TARGET[active.kind])
                box.scale.x = 0.040
                box.points = [point(corners[index]) for i in range(8) for mask in (1, 2, 4) if not i & mask
                              for index in (i, i | mask)]
                markers.append(box)
        for index, (symbol, segments) in enumerate(self.highlights.items()):
            highlight = marker(frame, "scene object highlights", index, Marker.LINE_LIST, ACTIVE_PATH)
            highlight.scale.x = 0.035
            highlight.points = [point(xyz) for xyz in segments]
            markers.append(highlight)
            label = marker(frame, "scene object labels", index, Marker.TEXT_VIEW_FACING, ACTIVE_PATH)
            label.scale.z = 0.20
            label.pose.position = point((
                sum(p[0] for p in segments) / len(segments),
                sum(p[1] for p in segments) / len(segments),
                max(p[2] for p in segments) + 0.12,
            ))
            label.text = symbol
            markers.append(label)
        self.publisher.publish(MarkerArray(markers=markers))


def display(name, kind, topic, *, latched=True, key="Topic"):
    return {
        "Class": f"rviz_default_plugins/{kind}", "Name": name, "Enabled": True, "Value": True,
        key: {"Value": topic, "Reliability Policy": "Reliable",
              "Durability Policy": "Transient Local" if latched else "Volatile",
              "History Policy": "Keep Last", "Depth": 5},
    }


def start_spot(node, robot, directory, processes, timeout, physics):
    from sensor_msgs.msg import JointState

    xacro = Path(get_package_share_directory("spot_description")) / "urdf/spot.urdf.xacro"
    urdf = subprocess.run(
        ["ros2", "run", "xacro", "xacro", str(xacro), *(["arm:=true"] if physics else [])], check=True, text=True,
        capture_output=True, timeout=timeout,
    ).stdout
    root = ElementTree.fromstring(urdf)
    model_prefix = f"{robot.sim.world.robot.name}/spot/"
    params = directory / "spot.yaml"
    params.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
        "robot_description": urdf, "frame_prefix": model_prefix,
    }}}))
    joints = JointState()
    for joint in root.findall("joint"):
        if joint.attrib["type"] == "revolute":
            name = joint.attrib["name"]
            joints.name.append(name)
            joints.position.append(-1.5 if name.endswith("_knee") else 0.75 if name.endswith("_hip_y") else 0.0)
    defaults = tuple(joints.position)
    if physics:
        from ..physics.gait import standing_targets
        from ..physics.model import ARM_STOW

        standing = {**standing_targets(), **ARM_STOW}
        defaults = tuple(standing.get(name, value) for name, value in zip(joints.name, defaults))
    topic = "physics/visual_joint_states" if physics else "joint_states"
    publisher = node.create_publisher(JointState, topic, 10)

    def publish():
        if physics:
            if robot.sim.controller is not None and robot.sim.controller.positions:
                return
            joints.position = [
                robot.sim.final_joint_positions.get(name, value) for name, value in zip(joints.name, defaults)
            ]
        joints.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(joints)

    node.create_timer(STEP, publish)
    transform = robot.transform(robot.body, f"{model_prefix}body")
    transform.transform.translation.z = 0.0 if physics else 0.56
    # Keep the executor's map->odom and the model mount together in the static cache.
    robot.static_tf.sendTransform([robot.transform(robot.map, robot.odom), transform])
    with (directory / "robot_state_publisher.log").open("w") as log:
        processes.append(subprocess.Popen([
            "ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args",
            "-r", f"__ns:={node.get_namespace()}", "-r", "__node:=spark_robot_state",
            "-r", f"joint_states:={topic}",
            "--params-file", str(params),
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            env={**os.environ, "ROS_LOG_DIR": str(directory)}))
    return f"{model_prefix}front_left_lower_leg"


@contextmanager
def visualized(scenario, options, driver, executor, robot, *, graph_topic=None, chat=False):
    if scenario.settings.visualization == "none":
        yield
        return
    if not isfinite(options.visualization_timeout) or options.visualization_timeout <= 0:
        raise ValueError("visualization timeout must be finite and positive")
    with TemporaryDirectory(prefix="viewer-") as temporary:
        directory = Path(temporary)
        try:
            kwargs = {"graph_topic": graph_topic} if graph_topic else {}
            if chat:
                kwargs["chat"] = True
            with rviz_session(scenario, options, driver, executor, robot, directory, **kwargs) as control:
                yield control
        except Exception:
            show_log_tails(directory)
            raise
        finally:
            export_diagnostics(directory, options.output, "viewers", directory.name)


@contextmanager
def rviz_session(scenario, options, driver, executor, robot, directory, *, graph_topic=None, chat=False):
    processes = []
    try:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        namespace = driver.get_namespace().rstrip("/")
        robot_topic = f"{namespace}/sim/markers"
        action_topic = f"{namespace}/sim/action_markers"
        robot_display = display("Traversability, obstacles and robot footprint", "MarkerArray", robot_topic,
                                latched=False)
        displays = [robot_display, display("Plan and task state", "MarkerArray", action_topic)]
        topics = [robot_topic, action_topic]
        rviz_name = f"spark_rviz_{uuid4().hex}"
        control = RunControl(driver, rviz_name, qos)
        actions = ActionDisplay(driver, action_topic, robot, control.status)
        robot.action_display = actions
        actions.update()
        graph = scenario.graph if scenario.graph is not None else load_snapshot(scenario.graph_path)[0]
        scene_displays, scene_topics, received_scene_topics = start_scene_visualizer(
            options.hydra_config, scenario.graph_path, graph, robot.map, namespace, directory, driver, processes, qos,
            graph_topic=graph_topic, world_data=scenario.world_data,
        )
        displays[:0] = scene_displays
        topics.extend(scene_topics)
        model_frame = None
        tf = None
        if options.robot_model == "spot":
            model_frame = start_spot(driver, robot, directory, processes, options.visualization_timeout,
                                     scenario.settings.simulator == "physics")
            tf = Buffer()
            listener = TransformListener(tf, driver)
            description_topic = f"{namespace}/robot_description"
            model = display("Spot", "RobotModel", description_topic, key="Description Topic")
            model.update({"Description Source": "Topic", "TF Prefix": f"{namespace.strip('/')}/spot",
                          "Visual Enabled": True, "Collision Enabled": False})
            displays.append(model)
            topics.append(description_topic)

        config = directory / "simulation.rviz"
        default_config = Path(get_package_share_directory("rviz_common")) / "default.rviz"
        rviz_config = yaml.safe_load(default_config.read_text())
        rviz_config["Panels"].append({"Class": "spark_rviz_ready/ReadyPanel", "Name": "Simulation"})
        manager = rviz_config["Visualization Manager"]
        manager["Displays"] = [item for item in manager["Displays"]
                               if item.get("Class") != "rviz_default_plugins/Grid"] + displays
        manager["Global Options"]["Fixed Frame"] = robot.map
        manager["Views"]["Current"]["Focal Point"] = {
            "X": robot.sim.point[0], "Y": robot.sim.point[1], "Z": robot.sim.elevation,
        }
        config.write_text(yaml.safe_dump(rviz_config, sort_keys=False))
        robot.publish_pose()
        with (directory / "rviz.log").open("w") as log:
            rviz = subprocess.Popen([
                "rviz2", "-d", str(config), "--ros-args", "-r", f"__node:={rviz_name}",
            ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                env={**os.environ, "ROS_LOG_DIR": str(directory),
                     "XDG_CONFIG_HOME": str(directory), "XDG_CACHE_HOME": str(directory / "cache")})
        processes.append(rviz)
        control.rviz = rviz
        deadline = time.monotonic() + options.visualization_timeout
        while True:
            missing = [topic for topic in topics if not any(
                endpoint.node_name == rviz_name for endpoint in driver.get_subscriptions_info_by_topic(topic)
            )]
            missing.extend(f"first message on {topic}" for topic in scene_topics if topic not in received_scene_topics)
            if model_frame and not tf.can_transform(robot.map, model_frame, Time()):
                missing.append(f"TF {robot.map} -> {model_frame}")
            if any(process.poll() is not None for process in processes):
                raise RuntimeError("visualization process exited before readiness")
            if control.ready and not missing:
                break
            if time.monotonic() >= deadline:
                pending = missing + ([] if control.ready else ["RViz update loop"])
                raise RuntimeError(f"visualization startup timed out waiting for {', '.join(pending)}")
            executor.spin_once(timeout_sec=STEP)
        if chat:
            control.state = "chat"
            control.status.publish(String(data="Waiting for chat"))
        else:
            print("RViz ready. Use Start simulation in the Simulation panel.", flush=True)
            control.state = "idle"
            control.status.publish(String(data="Ready to start"))
        yield control
    finally:
        robot.action_display = None
        for process in reversed(processes):
            stop(process)
