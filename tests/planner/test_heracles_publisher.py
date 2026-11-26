"""Verify the live Heracles publisher reads committed object moves from Neo4j."""

import os
import subprocess
import time
from collections import deque
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


def test_database_changes_appear_in_full_ros_snapshots(tmp_path, monkeypatch):
    import rclpy
    import spark_dsg
    from hydra_msgs.msg import DsgUpdate
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from spark_navigation_sim.io.scenario_schema import load_scenario
    from spark_navigation_sim.ros.planner_runner import heracles_session

    monkeypatch.syspath_prepend("/opt/heracles-python")
    from neo4j import GraphDatabase

    source = ROOT / "scenarios/planning/relocate_swivel_chair.yaml"
    scenario = load_scenario(source)
    expected = {"x": -3.94, "y": 34.65, "z": 1.38}
    scenario.data["initial_state"]["objects"] = {"o158": expected}
    (tmp_path / "logs").mkdir()
    (tmp_path / "resolved_scenario.yaml").write_text(yaml.safe_dump(scenario.data))
    object_id = spark_dsg.NodeSymbol("O", 158)
    frame = scenario.world.frame

    rclpy.init(args=[])
    node = Node("inspect_heracles_snapshot")
    try:
        with heracles_session(scenario, tmp_path, lambda: None, logs=tmp_path / "logs") as (topic, check):
            messages = deque(maxlen=1)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            def on_snapshot(message):
                messages.append(message)

            node.create_subscription(DsgUpdate, topic, on_snapshot, qos)

            def receive_after(sequence, expected_x=None):
                deadline = time.monotonic() + 45
                while time.monotonic() < deadline:
                    check()
                    rclpy.spin_once(node, timeout_sec=0.1)
                    if messages and messages[-1].sequence_number > sequence:
                        msg = messages[-1]
                        assert msg.full_update and msg.header.frame_id == frame
                        graph = spark_dsg.DynamicSceneGraph.from_binary(bytes(msg.layer_contents))
                        sequence = msg.sequence_number
                        position = graph.get_node(object_id.value).attributes.position
                        if expected_x is None or position[0] == pytest.approx(expected_x):
                            return sequence, graph
                pytest.fail(f"No further Heracles snapshots. See {tmp_path / 'logs/heracles.log'}")

            first_sequence, initial = receive_after(0)
            assert not initial.has_mesh()
            assert initial.num_nodes() == scenario.graph.num_nodes()
            assert initial.num_edges() == scenario.graph.num_edges()
            original = initial.get_node(object_id.value).attributes.position
            assert original == pytest.approx([expected[axis] for axis in ("x", "y", "z")])

            for filename, command in {
                "DsgUpdate.msg": ["interface", "show", "hydra_msgs/msg/DsgUpdate"],
                "topic-list.txt": ["topic", "list", "--no-daemon", "-t"],
                "topic-info.txt": ["topic", "info", "--no-daemon", "--verbose", topic],
            }.items():
                with (tmp_path / filename).open("w") as report:
                    subprocess.run(["ros2", *command], stdout=report, check=True, timeout=15)
            assert f"{topic} [hydra_msgs/msg/DsgUpdate]" in (tmp_path / "topic-list.txt").read_text()

            auth = (os.environ["HERACLES_NEO4J_USERNAME"], os.environ["HERACLES_NEO4J_PASSWORD"])
            new_x = float(original[0] + 0.3)
            with GraphDatabase.driver(os.environ["HERACLES_NEO4J_URI"], auth=auth) as db:
                records, _, _ = db.execute_query(
                    """
                    MATCH (:SimulationGraph {runId: $run_id})-[:HAS_OBJECT]->(o:Object {nodeSymbol: $symbol})
                    SET o.bbox_center = point({
                        x: o.bbox_center.x + ($x - o.center.x), y: o.bbox_center.y, z: o.bbox_center.z
                    }), o.center = point({x: $x, y: o.center.y, z: o.center.z})
                    RETURN count(o) AS moved
                    """,
                    run_id=topic.rsplit("graph_", 1)[-1], symbol=object_id.str(True), x=new_x,
                )
                assert records[0]["moved"] == 1

            _, updated = receive_after(first_sequence, expected_x=new_x)
            attrs = updated.get_node(object_id.value).attributes
            assert attrs.position == pytest.approx([new_x, *original[1:]])
            original_box = initial.get_node(object_id.value).attributes.bounding_box.world_P_center
            assert attrs.bounding_box.world_P_center == pytest.approx([original_box[0] + 0.3, *original_box[1:]])
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
