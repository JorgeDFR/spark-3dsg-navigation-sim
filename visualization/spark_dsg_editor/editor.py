"""RViz displays and interactive markers for manual Spark-DSG object editing."""

from collections import Counter
from dataclasses import replace
from functools import partial
from math import atan2, remainder, sqrt, tau

from geometry_msgs.msg import Point, PointStamped
from interactive_markers import InteractiveMarkerServer
from interactive_markers.menu_handler import MenuHandler
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from spark_dsg import NodeSymbol
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback
from visualization_msgs.msg import Marker, MarkerArray

from .document import UNLABELED
from .geometry import IDENTITY

FRAME = "map"
BOX_COLOR = (0.25, 0.75, 0.95, 0.70)
LABEL_COLOR = (1.0, 1.0, 1.0, 0.95)
SELECTED_COLOR = (1.0, 0.75, 0.16, 1.0)
AXIS_COLORS = ((0.95, 0.25, 0.22, 1.0), (0.35, 0.88, 0.30, 1.0), (0.30, 0.57, 1.0, 1.0))
HALF = sqrt(0.5)
AXES = (IDENTITY, (0.0, 0.0, HALF, HALF), (0.0, -HALF, 0.0, HALF))


def xyz(point):
    return (point.x, point.y, point.z)


def orient(quaternion, values):
    quaternion.x, quaternion.y, quaternion.z, quaternion.w = map(float, values)


def point(values):
    return Point(x=float(values[0]), y=float(values[1]), z=float(values[2]))


def marker(kind, color, size):
    msg = Marker(type=kind)
    msg.header.frame_id = FRAME
    msg.pose.orientation.w = 1.0
    msg.color.r, msg.color.g, msg.color.b, msg.color.a = color
    msg.scale.x = msg.scale.y = msg.scale.z = size
    return msg


def handle(name, position, size, orientation=IDENTITY):
    msg = InteractiveMarker(name=name, scale=float(size))
    msg.header.frame_id = FRAME
    msg.pose.position = point(position)
    orient(msg.pose.orientation, orientation)
    return msg


def control(name, mode, axis=0, shape=None):
    msg = InteractiveMarkerControl(name=name, interaction_mode=mode, always_visible=True)
    orient(msg.orientation, AXES[axis])
    if shape is not None:
        shape.header.frame_id = ""
        msg.markers = [shape]
    return msg


def move_anchor(box):
    top = max(corner[2] for corner in box.outline())
    return (*box.center[:2], float(top) + 0.35)


def object_anchors(objects):
    """Keep selection dots separately clickable when object anchors coincide."""
    counts = Counter()
    anchors = {}
    for key, obj in objects.items():
        box = obj.box
        if box is None:
            x, y, z = obj.position
            z += 0.12
        else:
            x, y, z = box.rotation.apply([length / 2 + 0.09 for length in box.size]) + box.center
        location = (round(x, 2), round(y, 2), round(z, 2))
        offset = 0.25 * counts[location]
        counts[location] += 1
        anchors[key] = (x + offset, y + offset, z + offset)
    return anchors


class GraphEditor(Node):
    def __init__(self, namespace, document, destination):
        super().__init__("graph_editor", namespace=namespace)
        self.document = document
        self.destination = destination
        self.selected = None
        self.menu_anchor = None
        self.edit_handles = []
        self.button_anchors = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.boxes = self.create_publisher(Marker, "boxes", qos)
        self.highlight = self.create_publisher(Marker, "selected_box", qos)
        self.labels = self.create_publisher(MarkerArray, "object_labels", qos)
        self.server = InteractiveMarkerServer(self, f"{namespace}/handles")
        self.create_subscription(PointStamped, "add_object", self.add, 10)
        self.menu = self.make_menu()
        self.selected_menu = self.make_menu(selected=True)
        self.redraw()

    def make_menu(self, *, selected=False):
        menu = MenuHandler()
        menu.insert("Save graph copy", callback=self.save)
        menu.insert("Undo last edit", callback=self.undo)
        if selected:
            menu.insert("Delete object", callback=self.delete)
            root = menu.insert("Set label")
            menu.insert("Unlabeled", parent=root, callback=partial(self.relabel, UNLABELED))
            groups = {}
            for value, name in sorted(self.document.labels.items(), key=lambda item: item[1].casefold()):
                group = name[:1].upper() or "Other"
                if group not in groups:
                    groups[group] = menu.insert(group, parent=root)
                menu.insert(f"{name} ({value})", parent=groups[group], callback=partial(self.relabel, value))
        return menu

    def pick(self, feedback):
        previous = self.selected
        self.selected = int(feedback.marker_name.removeprefix("object_"))
        self.redraw(previous)

    def add(self, msg):
        try:
            if msg.header.frame_id != FRAME:
                raise ValueError(f"Expected a point in {FRAME}, got {msg.header.frame_id!r}")
            previous = self.selected
            self.selected = self.document.add(xyz(msg.point))
            self.redraw(previous)
        except ValueError as error:
            self.get_logger().error(str(error))

    def undo(self, _feedback):
        previous = self.selected
        node_id = self.document.undo()
        if node_id is None:
            return
        self.selected = node_id if node_id in self.document.objects else None
        self.redraw(previous, node_id)

    def relabel(self, label, feedback):
        node_id = int(feedback.marker_name.removeprefix("object_"))
        if node_id == self.selected:
            self.document.relabel(node_id, label)
            self.redraw()

    def delete(self, feedback):
        node_id = int(feedback.marker_name.removeprefix("object_"))
        if node_id == self.selected:
            self.document.delete(node_id)
            self.selected = None
            self.redraw()

    def save(self, _feedback):
        try:
            self.document.save(self.destination)
        except (OSError, RuntimeError, ValueError) as error:
            self.get_logger().error(f"Could not save graph: {error}")
        else:
            print(f"Saved graph to {self.destination}", flush=True)

    def redraw(self, *changed):
        objects = self.document.objects
        anchors = object_anchors(objects)
        msg = marker(Marker.LINE_LIST, BOX_COLOR, 0.022)
        msg.points = [point(corner) for key, value in objects.items() if key != self.selected and value.box is not None
                      for corner in value.box.outline()]
        if not msg.points:
            msg.action = Marker.DELETE
        self.boxes.publish(msg)
        self.publish_labels(anchors)

        updates = {key for key, anchor in anchors.items() if self.button_anchors.get(key) != anchor}
        updates.update(key for key in (*changed, self.selected) if key in anchors)
        for key in self.button_anchors.keys() - anchors.keys():
            self.server.erase(f"object_{key}")
        self.button_anchors = anchors
        for key in updates:
            msg = handle(f"object_{key}", anchors[key], 0.2)
            selected = key == self.selected
            ball = marker(Marker.SPHERE, SELECTED_COLOR if selected else BOX_COLOR, 0.13)
            msg.controls = [control("select", InteractiveMarkerControl.BUTTON, shape=ball)]
            self.server.insert(msg, feedback_callback=self.pick, feedback_type=InteractiveMarkerFeedback.BUTTON_CLICK)
            menu = self.selected_menu if selected else self.menu
            menu.apply(self.server, msg.name)

        if self.selected is not None:
            self.menu_anchor = anchors[self.selected]
        if not anchors and self.menu_anchor is not None:
            actions = handle("graph_actions", self.menu_anchor, 0.75)
            actions.description = "Graph actions"
            button = marker(Marker.CUBE, SELECTED_COLOR, 0.18)
            actions.controls = [control("actions", InteractiveMarkerControl.MENU, shape=button)]
            self.server.insert(actions)
            self.menu.apply(self.server, actions.name)
        elif self.server.get("graph_actions") is not None:
            self.server.erase("graph_actions")

        previous_handles, self.edit_handles = self.edit_handles, []
        box = objects[self.selected].box if self.selected is not None else None
        self.publish_highlight(box)
        if box is not None:
            self.make_handles(box)
        for name in set(previous_handles).difference(self.edit_handles):
            self.server.erase(name)
        self.server.applyChanges()

    def publish_labels(self, anchors):
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = FRAME
        labels = [clear]
        for index, (key, (x, y, z)) in enumerate(anchors.items(), start=1):
            selected = key == self.selected
            label = marker(Marker.TEXT_VIEW_FACING, SELECTED_COLOR if selected else LABEL_COLOR,
                           0.26 if selected else 0.20)
            label.id = index
            label.pose.position = point((x, y, z + 0.20))
            label_name = self.document.label_name(self.document.objects[key].label)
            label.text = f"{label_name} [{NodeSymbol(key).str()}]"
            labels.append(label)
        self.labels.publish(MarkerArray(markers=labels))

    def publish_highlight(self, box=None):
        msg = marker(Marker.LINE_LIST, SELECTED_COLOR, 0.035)
        if box is None:
            msg.action = Marker.DELETE
        else:
            msg.points = [point(corner) for corner in box.outline()]
        self.highlight.publish(msg)

    def make_handles(self, box):
        size = min(1.3, max(0.45, max(box.size) * 0.75))
        prefix = f"edit_{self.selected}"
        center = handle(f"{prefix}_center", move_anchor(box), size)
        center.controls = [control(f"move_{axis}", InteractiveMarkerControl.MOVE_AXIS, axis) for axis in range(3)]
        center.controls.append(control("rotate", InteractiveMarkerControl.ROTATE_AXIS, 2))
        self.register_drag(center)

        for axis in range(3):
            for sign in (-1, 1):
                face = handle(f"{prefix}_face_{axis}_{sign}", box.face_handle(axis, sign), size, box.orientation)
                grip = marker(Marker.CUBE, AXIS_COLORS[axis], 0.11)
                face.controls = [control("resize", InteractiveMarkerControl.MOVE_AXIS, axis, shape=grip)]
                self.register_drag(face, axis, sign)

    def register_drag(self, msg, axis=None, sign=None):
        self.edit_handles.append(msg.name)
        self.server.insert(msg, feedback_callback=partial(self.drag, axis, sign))

    def drag(self, axis, sign, feedback):
        if feedback.event_type not in (InteractiveMarkerFeedback.POSE_UPDATE, InteractiveMarkerFeedback.MOUSE_UP):
            return
        node_id = self.selected
        if node_id is None or feedback.marker_name not in self.edit_handles:
            return
        value = self.document.objects[node_id]
        pose = feedback.pose
        release = feedback.event_type == InteractiveMarkerFeedback.MOUSE_UP
        try:
            if axis is not None:
                box = value.box.resize(axis, sign, xyz(pose.position))
            elif feedback.control_name == "rotate":
                yaw = remainder(2 * atan2(pose.orientation.z, pose.orientation.w), tau)
                box = value.box.rotate(yaw)
            else:
                center = tuple(p + current - start for p, current, start in
                               zip(value.box.center, xyz(pose.position), move_anchor(value.box)))
                box = value.box.move(center)
            if release:
                self.document.set_object(node_id, replace(value, box=box))
            elif box.valid():
                self.publish_highlight(box)
        except ValueError as error:
            self.get_logger().error(str(error))
        finally:
            if release:
                self.redraw()
