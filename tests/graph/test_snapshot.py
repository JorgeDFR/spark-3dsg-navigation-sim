"""Test the locked Spark-DSG library and Hydra ROS transport in the graph image."""

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
import rclpy
import spark_dsg
from hydra_msgs.msg import DsgUpdate
from rclpy.node import Node

from spark_navigation_sim.io.graph_io import load_snapshot, summarize, validate_world_binding
from spark_navigation_sim.io.scenario_schema import InputError, load_yaml

ROOT = Path(__file__).resolve().parents[2]
TOPIC = "/hilbert/sim/graph"


@pytest.fixture
def synthetic(tmp_path):
    graph = spark_dsg.DynamicSceneGraph()
    world = load_yaml(ROOT / "tests/fixtures/worlds/office_loop.yaml")
    waypoints = world["navigation"]["waypoints"]
    for i, point in enumerate(waypoints.values()):
        node_id = spark_dsg.NodeSymbol("p", i).value
        attributes = spark_dsg.PlaceNodeAttributes()
        attributes.position = [point["x"], point["y"], 0.0]
        assert graph.add_node("PLACES", node_id, attributes)
        point["dsg_node"] = str(node_id)
    for a, b in world["navigation"]["edges"]:
        assert graph.insert_edge(int(waypoints[a]["dsg_node"]), int(waypoints[b]["dsg_node"]))
    path = tmp_path / "dsg.json"
    graph.save(str(path), False)
    return path, world


def test_snapshot_bindings_and_binary_round_trip(synthetic):
    path, world = synthetic
    graph, checksum = load_snapshot(path)
    assert len(checksum) == 64
    validate_world_binding(graph, world, "PLACES")
    decoded = spark_dsg.DynamicSceneGraph.from_binary(graph.to_binary(False))
    assert summarize(decoded) == summarize(graph)
    validate_world_binding(decoded, world, "PLACES")

    world["navigation"]["waypoints"]["c"]["x"] = 1.1
    with pytest.raises(InputError, match="world XY does not match"):
        validate_world_binding(graph, world, "PLACES")
    world["navigation"]["waypoints"]["c"]["dsg_node"] = "987"
    with pytest.raises(InputError, match="absent"):
        validate_world_binding(graph, world, "PLACES")


@pytest.mark.parametrize("extension", [".json", ".sparkdsg"])
def test_resave_accepts_meshless_graphs(synthetic, tmp_path, extension):
    path, world = synthetic
    graph = spark_dsg.DynamicSceneGraph.load(path)
    source = tmp_path / f"source{extension}"
    destination = tmp_path / f"resaved{extension}"
    graph.save(source, include_mesh=False)

    subprocess.run([
        sys.executable, str(ROOT / "scripts/python/resave_graph.py"), str(source), str(destination),
    ], check=True)

    updated = spark_dsg.DynamicSceneGraph.load(destination)
    assert summarize(updated) == summarize(graph)
    validate_world_binding(updated, world, "PLACES")


@pytest.mark.parametrize("layer_name", [spark_dsg.DsgLayers.PLACES, spark_dsg.DsgLayers.MESH_PLACES])
def test_placement_uses_the_original_attachment_layer(layer_name):
    from spark_navigation_sim.io.heracles_manipulation import placement_attachments

    graph = spark_dsg.DynamicSceneGraph()
    for name in (spark_dsg.DsgLayers.PLACES, spark_dsg.DsgLayers.MESH_PLACES):
        key = spark_dsg.DsgLayers.name_to_layer_id(name)
        if not graph.has_layer(name):
            graph.add_layer(key.layer, key.partition, name)
    obj = spark_dsg.NodeSymbol("O", 1).value
    assert graph.add_node(spark_dsg.DsgLayers.OBJECTS, obj, spark_dsg.ObjectNodeAttributes())
    other_layer = spark_dsg.DsgLayers.MESH_PLACES if layer_name == spark_dsg.DsgLayers.PLACES else spark_dsg.DsgLayers.PLACES
    source, nearest, other = (spark_dsg.NodeSymbol("p", index).value for index in range(3))
    for name, node, position in (
        (layer_name, source, [0, 0, 0]),
        (layer_name, nearest, [1, 0, 0.5]),
        (other_layer, other, [1, 0, 0]),
    ):
        attrs = spark_dsg.PlaceNodeAttributes()
        attrs.position = position
        assert graph.add_node(name, node, attrs)
    assert graph.insert_edge(source, obj)
    assert placement_attachments(graph, obj, (1, 0, 0)) == {str(source): str(nearest)}


@pytest.mark.parametrize("external", [False, True], ids=["synthetic", "mapping-artifact"])
def test_late_volatile_subscriber_decodes_actual_hydra_message(synthetic, external, tmp_path):
    path, world = synthetic
    if external:
        external_path = os.environ.get("TEST_DSG")
        if not external_path:
            pytest.skip("set DSG to a read-only container path for the mapping-artifact gate")
        path, world = Path(external_path), None
    graph, checksum = load_snapshot(path)
    with (tmp_path / "publisher.log").open("w+") as log:
        process = subprocess.Popen([
            sys.executable, "-m", "spark_navigation_sim.ros.graph_publisher_node",
            "publish", str(path), "--frame", "hilbert/map",
        ], stdout=log, stderr=subprocess.STDOUT)
        try:
            # Wait for the publisher's first update before adding a volatile subscriber.
            log_path = tmp_path / "publisher.log"
            deadline = time.monotonic() + 15
            while "Published first DSG snapshot" not in log_path.read_text():
                assert process.poll() is None, log_path.read_text()
                assert time.monotonic() < deadline, "publisher startup timed out"
                time.sleep(0.05)
            rclpy.init(args=[])
            node = Node("graph_decode_contract", namespace="/hilbert")
            try:
                received = []
                node.create_subscription(DsgUpdate, TOPIC, received.append, 10)
                deadline = time.monotonic() + 12
                while not received and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert received, "timed out waiting for full snapshot"
                msg = received[0]
                assert msg.full_update and msg.sequence_number > 1
                assert msg.header.frame_id == "hilbert/map"
                assert not msg.deleted_nodes and not msg.deleted_edges
                decoded = spark_dsg.DynamicSceneGraph.from_binary(bytes(msg.layer_contents))
                expected = {**summarize(graph), "has_mesh": False}
                assert summarize(decoded) == expected
                assert set(decoded.node_lookup) == set(graph.node_lookup)
                if world is not None:
                    validate_world_binding(decoded, world, "PLACES")
                assert load_snapshot(path)[1] == checksum
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            log.seek(0)
            print(log.read())
