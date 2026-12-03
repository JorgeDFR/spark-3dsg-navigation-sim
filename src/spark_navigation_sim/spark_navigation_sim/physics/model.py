"""Generate an isolated Gazebo world and ros2_control model from Spot xacro."""

from pathlib import Path
from xml.etree import ElementTree as ET

import yaml

from .gait import standing_targets

WORLD_NAME = "spark_spot"
ARM_JOINTS = ("arm_sh0", "arm_sh1", "arm_el0", "arm_el1", "arm_wr0", "arm_wr1")
GRIPPER = "arm_f1x"
ARM_STOW = dict(zip(ARM_JOINTS, (0.0, -1.5, 2.6, 0.0, -1.1, 0.0)))
ARM_STOW[GRIPPER] = 0.0


def add(parent, tag, value=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    if value is not None:
        element.text = str(value)
    return element


def odometry(element, topic, frame, body):
    plugin = add(element, "plugin", filename="gz-sim-odometry-publisher-system",
                 name="gz::sim::systems::OdometryPublisher")
    add(plugin, "odom_topic", topic)
    add(plugin, "dimensions", 3)
    add(plugin, "odom_frame", frame)
    add(plugin, "robot_base_frame", body)


def box(link, role, size, color=None):
    element = add(link, role, name=role)
    add(add(add(element, "geometry"), "box"), "size", size)
    if color:
        mat = add(element, "material")
        add(mat, "ambient", color)
        add(mat, "diffuse", color)
    else:
        friction = add(add(add(element, "surface"), "friction"), "ode")
        add(friction, "mu", 1.2)
        add(friction, "mu2", 1.2)


def write_world(path, layout):
    root = ET.Element("sdf", {"version": "1.9"})
    world = add(root, "world", name=WORLD_NAME)
    physics = add(world, "physics", name="spot_physics", type="ignored")
    add(physics, "max_step_size", 0.002)
    add(physics, "real_time_factor", 1.0)
    for system, name in (("physics", "Physics"), ("user-commands", "UserCommands"),
                         ("scene-broadcaster", "SceneBroadcaster")):
        add(world, "plugin", filename=f"gz-sim-{system}-system", name=f"gz::sim::systems::{name}")
    light = add(world, "light", name="sun", type="directional")
    add(light, "pose", "0 0 10 0 0 0")
    add(light, "diffuse", "0.85 0.85 0.85 1")
    add(light, "direction", "-0.4 0.2 -1")
    floor = add(world, "model", name="floor")
    add(floor, "static", "true")
    xs, ys = zip(*layout.waypoints.values())
    center_x, center_y = ((min(axis) + max(axis)) / 2 for axis in (xs, ys))
    span_x, span_y = (max(axis) - min(axis) + 10.0 for axis in (xs, ys))
    add(floor, "pose", f"{center_x} {center_y} -0.05 0 0 0")
    link = add(floor, "link", name="floor")
    size = f"{span_x} {span_y} 0.1"
    box(link, "collision", size)
    box(link, "visual", size, "0.38 0.42 0.46 1")

    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def write_robot(root, share, directory, namespace):
    joint_limits = {}
    for joint in root.findall("joint[@type='revolute']"):
        limit = joint.find("limit")
        joint_limits[joint.attrib["name"]] = (float(limit.attrib["lower"]), float(limit.attrib["upper"]))
    initial = {**standing_targets(), **ARM_STOW}
    if missing := initial.keys() - joint_limits.keys():
        raise ValueError(f"Spot description missing controlled joints {sorted(missing)}")
    joints = list(initial)
    for mesh in root.findall(".//mesh"):
        url = mesh.attrib["filename"]
        prefix = "package://spot_description/"
        if url.startswith(prefix):
            mesh.set("filename", (share / url.removeprefix(prefix)).as_uri())

    params = directory / "controllers.yaml"
    params.write_text(yaml.safe_dump({
        f"{namespace}/controller_manager": {"ros__parameters": {
            "update_rate": 100,
            "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"},
            "joint_targets": {"type": "position_controllers/JointGroupPositionController"},
        }},
        f"{namespace}/joint_targets": {"ros__parameters": {"joints": joints}},
        f"{namespace}/joint_state_broadcaster": {"ros__parameters": {"use_local_topics": True}},
    }))
    control = add(root, "ros2_control", name="SpotGazebo", type="system")
    add(add(control, "hardware"), "plugin", "gz_ros2_control/GazeboSimSystem")
    for name, nominal in initial.items():
        joint = add(control, "joint", name=name)
        add(joint, "command_interface", name="position")
        add(add(joint, "state_interface", name="position"), "param", nominal, name="initial_value")
        add(joint, "state_interface", name="velocity")
    gazebo = add(root, "gazebo")
    plugin = add(gazebo, "plugin", filename="libgz_ros2_control-system",
                 name="gz_ros2_control::GazeboSimROS2ControlPlugin")
    add(plugin, "parameters", str(params))
    add(plugin, "position_proportional_gain", 0.35)
    ros = add(plugin, "ros")
    add(ros, "namespace", namespace)
    for topic in ("~/robot_description", "/robot_description", "robot_description"):
        add(ros, "remapping", f"{topic}:={namespace}/physics/robot_description")
    robot = namespace.strip("/")
    odometry(gazebo, f"{namespace}/physics/odom", f"{robot}/gazebo_floor", f"{robot}/base_link")
    model = directory / "spot.urdf"
    ET.ElementTree(root).write(model, encoding="utf-8", xml_declaration=True)
    return model, joints, joint_limits
