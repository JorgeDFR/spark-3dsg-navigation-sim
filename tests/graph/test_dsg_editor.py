"""Verify editor feedback and saving with the installed ROS and Spark-DSG APIs."""

from math import cos, pi, sin
from time import monotonic
from uuid import uuid4

import pytest
import rclpy
import spark_dsg
from geometry_msgs.msg import PointStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import InteractiveMarkerFeedback, Marker, MarkerArray

from visualization.spark_dsg_editor.document import GraphDocument, UNLABELED
from visualization.spark_dsg_editor.editor import FRAME, GraphEditor


def choose_menu_entry(node, node_id, title):
    name = f"object_{node_id}" if node_id is not None else "graph_actions"
    menu = node.selected_menu if node_id is not None else node.menu
    entry = next(entry for entry in node.server.get(name).menu_entries if entry.title == title)
    menu.processFeedback(InteractiveMarkerFeedback(
        marker_name=name, event_type=InteractiveMarkerFeedback.MENU_SELECT, menu_entry_id=entry.id,
    ))


def expect_labels(node, received, expected):
    deadline = monotonic() + 5.0
    while monotonic() < deadline:
        if received:
            actual = {marker.text for marker in received[-1].markers if marker.type == Marker.TEXT_VIEW_FACING
                      and marker.action == Marker.ADD}
            if actual == expected:
                return
        rclpy.spin_once(node, timeout_sec=0.1)
    pytest.fail(f"Timed out waiting for object labels {expected}")


def test_editor_labels_and_edits_objects_without_changing_the_source(tmp_path):
    source, destination = tmp_path / "source.json", tmp_path / "edited.json"
    graph = spark_dsg.DynamicSceneGraph()
    graph.set_labelspace(spark_dsg.Labelspace({14: "door", 19: "chair"}), "OBJECTS")
    place_id = spark_dsg.NodeSymbol("p", 8).value
    chair_id = spark_dsg.NodeSymbol("O", 9).value
    boxless_id = spark_dsg.NodeSymbol("O", 8).value
    place = spark_dsg.PlaceNodeAttributes()
    place.position = [2, 1, 0]
    chair = spark_dsg.ObjectNodeAttributes()
    chair.name = "Chair"
    chair.position = [0, 0, 0.5]
    chair.semantic_label = 19
    chair.mesh_connections = [0, 1]
    chair.bounding_box = spark_dsg.BoundingBox([2, 1, 1], [0, 0, 0.5])
    assert graph.add_node("PLACES", place_id, place)
    assert graph.add_node("OBJECTS", chair_id, chair)
    assert graph.insert_edge(place_id, chair_id)
    boxless = spark_dsg.ObjectNodeAttributes()
    boxless.position = [1.09, 0.59, 0.97]
    boxless.semantic_label = 91
    assert graph.add_node("OBJECTS", boxless_id, boxless)
    mesh = spark_dsg.Mesh(True, False, False, False)
    mesh.set_vertices([[0, 1, 0], [0, 0, 1], [0, 0, 0], [1, 1, 1], [0, 0, 0], [0, 0, 0]])
    mesh.set_faces([[0], [1], [2]])
    graph.mesh = mesh
    graph.save(source, include_mesh=True)
    original = source.read_bytes()

    document = GraphDocument(source)
    rclpy.init(args=[])
    node = GraphEditor(f"/editor_test_{uuid4().hex}", document, destination)
    try:
        received = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(MarkerArray, "object_labels", received.append, qos)
        expect_labels(node, received, {"chair [O9]", "Label 91 [O8]"})
        chair_dot = node.server.get(f"object_{chair_id}").pose.position
        boxless_dot = node.server.get(f"object_{boxless_id}").pose.position
        assert abs(chair_dot.z - boxless_dot.z) > 0.20
        node.pick(InteractiveMarkerFeedback(marker_name=f"object_{boxless_id}"))
        assert not node.edit_handles
        choose_menu_entry(node, boxless_id, "chair (19)")

        node.pick(InteractiveMarkerFeedback(marker_name=f"object_{chair_id}"))
        choose_menu_entry(node, chair_id, "door (14)")
        name = f"edit_{chair_id}_face_0_1"
        feedback = InteractiveMarkerFeedback(marker_name=name, control_name="resize",
                                             event_type=InteractiveMarkerFeedback.MOUSE_UP)
        feedback.pose = node.server.get(name).pose
        feedback.pose.position.x -= 0.5
        node.drag(0, 1, feedback)

        clicked = PointStamped()
        clicked.header.frame_id = FRAME
        clicked.point.x, clicked.point.y, clicked.point.z = 2.0, 1.0, 1.0
        node.add(clicked)
        new_id = node.selected
        placed = document.objects[new_id]
        assert placed.label == UNLABELED
        assert placed.position == placed.box.center == (2.0, 1.0, 1.0)
        assert placed.box.size == (0.5, 0.5, 0.5)
        expect_labels(node, received, {"door [O9]", "chair [O8]", "Unlabeled [O10]"})
        choose_menu_entry(node, new_id, "chair (19)")
        expect_labels(node, received, {"door [O9]", "chair [O8]", "chair [O10]"})
        name = f"edit_{new_id}_center"
        feedback = InteractiveMarkerFeedback(marker_name=name, control_name="rotate",
                                             event_type=InteractiveMarkerFeedback.MOUSE_UP)
        feedback.pose = node.server.get(name).pose
        feedback.pose.orientation.z, feedback.pose.orientation.w = sin(pi / 4), cos(pi / 4)
        node.drag(None, None, feedback)
        node.save(None)

        updated = spark_dsg.DynamicSceneGraph.load(destination)
        assert updated.get_layer("OBJECTS").num_nodes() == 3
        moved_box = updated.get_node(chair_id).attributes
        assert moved_box.semantic_label == 14 and moved_box.name == "Chair"
        assert tuple(moved_box.bounding_box.dimensions) == pytest.approx((1.5, 1, 1))
        assert tuple(moved_box.bounding_box.world_P_center) == pytest.approx((-0.25, 0, 0.5))
        assert tuple(moved_box.position) == tuple(chair.position)
        assert moved_box.mesh_connections == chair.mesh_connections
        assert updated.has_edge(place_id, chair_id)
        boxless = updated.get_node(boxless_id).attributes
        assert boxless.semantic_label == 19 and not boxless.bounding_box.is_valid()
        added = updated.get_node(new_id).attributes
        assert added.name == "chair" and added.semantic_label == 19
        assert tuple(added.position) == pytest.approx((2, 1, 1))
        assert tuple(added.bounding_box.dimensions) == pytest.approx((0.5, 0.5, 0.5))
        assert added.bounding_box.type == spark_dsg.BoundingBoxType.RAABB
        assert tuple(added.bounding_box.world_R_center[:, 0]) == pytest.approx((0, 1, 0), abs=1e-6)
        assert updated.has_edge(place_id, new_id)
        assert updated.mesh.to_binary() == mesh.to_binary()
        assert source.read_bytes() == original

        choose_menu_entry(node, new_id, "Delete object")
        node.pick(InteractiveMarkerFeedback(marker_name=f"object_{chair_id}"))
        choose_menu_entry(node, chair_id, "Delete object")
        expect_labels(node, received, {"chair [O8]"})
        node.save(None)
        reopened = spark_dsg.DynamicSceneGraph.load(destination)
        assert reopened.get_layer("OBJECTS").num_nodes() == 1
        assert not reopened.has_node(new_id)
        assert not reopened.has_node(chair_id)
        assert not reopened.has_edge(place_id, chair_id)
        assert reopened.has_node(place_id)

        node.pick(InteractiveMarkerFeedback(marker_name=f"object_{boxless_id}"))
        choose_menu_entry(node, boxless_id, "Delete object")
        expect_labels(node, received, set())
        choose_menu_entry(node, None, "Save graph copy")
        reopened = spark_dsg.DynamicSceneGraph.load(destination)
        assert reopened.get_layer("OBJECTS").num_nodes() == 0
        choose_menu_entry(node, None, "Undo last edit")
        assert node.server.get("graph_actions") is None

        node.undo(None)
        node.save(None)
        reopened = spark_dsg.DynamicSceneGraph.load(destination)
        assert not reopened.has_node(new_id)
        assert reopened.has_edge(place_id, chair_id)
        assert tuple(reopened.get_node(chair_id).attributes.bounding_box.dimensions) == pytest.approx((1.5, 1, 1))
        node.undo(None)
        expect_labels(node, received, {"door [O9]", "chair [O8]", "chair [O10]"})
    finally:
        node.server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
