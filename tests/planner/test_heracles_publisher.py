"""Verify the live Heracles publisher reads committed object moves from Neo4j."""

import os
import subprocess
import time
from collections import deque
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


def test_database_changes_appear_in_full_ros_snapshots(tmp_path):
    import rclpy
    import spark_dsg
    from hydra_msgs.msg import DsgUpdate
    from neo4j import GraphDatabase
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from spark_navigation_sim.domain.motion import Action
    from spark_navigation_sim.io.heracles_manipulation import manipulation_writer
    from spark_navigation_sim.io.scenario_schema import load_scenario
    from spark_navigation_sim.ros.planner_runner import heracles_session, reset_heracles
    from spark_navigation_sim.ros.processes import stop
    from spark_navigation_sim.ros.visualization import DEFAULT_HYDRA_CONFIG, start_scene_visualizer

    source = ROOT / "scenarios/planning/relocate_swivel_chair_shifted.yaml"
    scenario = load_scenario(source)
    expected = scenario.world.objects["o158"]
    (tmp_path / "logs").mkdir()
    (tmp_path / "resolved_scenario.yaml").write_text(yaml.safe_dump(scenario.data))
    object_id = spark_dsg.NodeSymbol("O", 158)
    frame = scenario.world.frame

    auth = (os.environ["HERACLES_NEO4J_USERNAME"], os.environ["HERACLES_NEO4J_PASSWORD"])
    assert os.environ.get("HERACLES_TEMPORARY_SIDECAR") == "1"
    with GraphDatabase.driver(os.environ["HERACLES_NEO4J_URI"], auth=auth) as db:
        db.execute_query("CREATE (:Object {nodeSymbol: 'STALE_TEST_OBJECT'})", database_="neo4j")

    rclpy.init(args=[])
    node = Node("inspect_heracles_snapshot")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    processes = []
    try:
        with heracles_session(scenario, tmp_path, lambda: None, logs=tmp_path / "logs") as (topic, check):
            messages = deque(maxlen=1)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            def on_snapshot(message):
                messages.append(message)

            node.create_subscription(DsgUpdate, topic, on_snapshot, qos)

            def receive_after(sequence, matches=lambda graph: True):
                deadline = time.monotonic() + 45
                while time.monotonic() < deadline:
                    check()
                    executor.spin_once(timeout_sec=0.1)
                    if messages and messages[-1].sequence_number > sequence:
                        msg = messages[-1]
                        assert msg.full_update and msg.header.frame_id == frame
                        graph = spark_dsg.DynamicSceneGraph.from_binary(bytes(msg.layer_contents))
                        sequence = msg.sequence_number
                        if matches(graph):
                            return sequence, graph
                pytest.fail(f"No further Heracles snapshots. See {tmp_path / 'logs/heracles.log'}")

            first_sequence, initial = receive_after(0)
            assert not initial.has_mesh()
            assert initial.num_nodes() == scenario.graph.num_nodes()
            assert initial.num_edges() == scenario.graph.num_edges()
            original = initial.get_node(object_id.value).attributes.position
            assert original == pytest.approx(expected)

            _, topics, received = start_scene_visualizer(
                DEFAULT_HYDRA_CONFIG, scenario.graph_path, scenario.graph, frame,
                "/heracles_visualizer_test", tmp_path, node, processes, qos, graph_topic=topic,
            )
            assert set(topics) == {"/heracles_visualizer_test/hydra_visualizer/graph",
                                   "/heracles_visualizer_test/hydra_scene_mesh/mesh"}
            deadline = time.monotonic() + 45
            while set(topics) - received:
                check()
                assert all(process.poll() is None for process in processes)
                assert time.monotonic() < deadline, f"Missing Hydra outputs: {set(topics) - received}"
                executor.spin_once(timeout_sec=0.1)

            for filename, command in {
                "DsgUpdate.msg": ["interface", "show", "hydra_msgs/msg/DsgUpdate"],
                "topic-list.txt": ["topic", "list", "--no-daemon", "-t"],
                "topic-info.txt": ["topic", "info", "--no-daemon", "--verbose", topic],
            }.items():
                with (tmp_path / filename).open("w") as report:
                    subprocess.run(["ros2", *command], stdout=report, check=True, timeout=15)
            assert f"{topic} [hydra_msgs/msg/DsgUpdate]" in (tmp_path / "topic-list.txt").read_text()

            new_x = float(original[0] + 0.3)
            with GraphDatabase.driver(os.environ["HERACLES_NEO4J_URI"], auth=auth) as db:
                stale, _, _ = db.execute_query("MATCH (o:Object {nodeSymbol: 'STALE_TEST_OBJECT'}) RETURN o")
                assert not stale
                labels, _, _ = db.execute_query("MATCH (n) RETURN DISTINCT labels(n)[0] AS label")
                assert {row["label"] for row in labels} == {"Object", "Place", "MeshPlace", "Room", "Building", "Robot"}
                info, _, _ = db.execute_query("""
                    MATCH (p:Place)-[:CONTAINS]->(o:Object {nodeSymbol: $symbol})
                    RETURN p.nodeSymbol AS parent, keys(o) AS properties
                """, symbol=object_id.str(True))
                assert info and "nodeId" not in info[0]["properties"]
                records, _, _ = db.execute_query(
                    """
                    MATCH (o:Object {nodeSymbol: $symbol})
                    SET o.bbox_center = point({
                        x: o.bbox_center.x + ($x - o.center.x), y: o.bbox_center.y, z: o.bbox_center.z
                    }), o.center = point({x: $x, y: o.center.y, z: o.center.z})
                    RETURN count(o) AS moved
                    """,
                    symbol=object_id.str(True), x=new_x,
                )
                assert records[0]["moved"] == 1

            updated_sequence, updated = receive_after(
                first_sequence, lambda graph: graph.get_node(object_id.value).attributes.position[0]
                == pytest.approx(new_x),
            )
            attrs = updated.get_node(object_id.value).attributes
            assert attrs.position == pytest.approx([new_x, *original[1:]])
            original_box = initial.get_node(object_id.value).attributes.bounding_box.world_P_center
            assert attrs.bounding_box.world_P_center == pytest.approx([original_box[0] + 0.3, *original_box[1:]])

            original_parent, = initial.get_node(object_id.value).parents()
            place_layer = initial.get_layer(spark_dsg.DsgLayers.PLACES)
            target_parent = max(place_layer.nodes, key=lambda place: abs(place.attributes.position[0] - original[0]))
            target = tuple(map(float, target_parent.attributes.position))
            with manipulation_writer(scenario.graph, scenario.world.robot.name) as write:
                write(Action("PICK", object_id="o158"))
                picked_sequence, picked = receive_after(
                    updated_sequence, lambda graph: graph.find_node(object_id.value) is None,
                )
                assert not picked.has_edge(original_parent, object_id.value)
                with GraphDatabase.driver(os.environ["HERACLES_NEO4J_URI"], auth=auth) as db:
                    held, _, _ = db.execute_query("""
                        MATCH (r:Robot)-[:HOLDS]->(o:Object {nodeSymbol: $symbol})
                        RETURN r.name AS robot, EXISTS { MATCH ()-[:CONTAINS]->(o) } AS attached
                    """, symbol=object_id.str(True))
                    assert dict(held[0]) == {"robot": scenario.world.robot.name, "attached": False}
                write(Action("PLACE", object_id="o158", target=target))
                placed_sequence, placed = receive_after(
                    picked_sequence, lambda graph: graph.find_node(object_id.value) is not None,
                )
                placed_node = placed.get_node(object_id.value)
                assert placed_node.attributes.position[:2] == pytest.approx(target[:2])
                assert placed_node.attributes.position[2] > target[2]
                placed_box = placed_node.attributes.bounding_box
                assert min(corner[2] for corner in placed_box.corners()) == pytest.approx(target[2], abs=1e-5)
                assert placed_node.attributes.semantic_label == attrs.semantic_label
                assert placed_node.attributes.bounding_box.world_P_center == pytest.approx(
                    attrs.bounding_box.world_P_center + (placed_node.attributes.position - attrs.position),
                )
                assert set(placed_node.parents()) == {target_parent.id.value}
                assert not placed.has_edge(original_parent, object_id.value)

            reset_heracles(node, executor, topic, frame, check)
            _, restored = receive_after(
                placed_sequence, lambda graph: graph.get_node(object_id.value).attributes.position
                == pytest.approx(expected),
            )
            assert restored.has_edge(original_parent, object_id.value)
            assert restored.get_node(object_id.value).attributes.bounding_box.world_P_center == pytest.approx(original_box)
    finally:
        for process in reversed(processes):
            stop(process)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
