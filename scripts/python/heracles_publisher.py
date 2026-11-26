# SPDX-License-Identifier: Apache-2.0 OR GPL-3.0-only
"""Publish the attempt's scene graph from Neo4j using Heracles object records."""

import argparse
import os
from math import isfinite
from pathlib import Path

import rclpy
import spark_dsg
from heracles.graph_interface import obj_to_dict
from heracles.query_interface import Neo4jWrapper
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

from spark_navigation_sim.io.graph_io import load_snapshot, object_symbol
from spark_navigation_sim.io.scenario_schema import load_yaml, xyz
from spark_navigation_sim.ros.graph_publisher_node import SnapshotPublisher

IMPORT_OBJECTS = """
MATCH (g:SimulationGraph {runId: $run_id})
UNWIND $objects AS entry
MERGE (g)-[:HAS_OBJECT]->(o:Object {nodeId: entry.nodeId})
SET o.nodeSymbol = entry.nodeSymbol,
    o.center = point({x: entry.pos_x, y: entry.pos_y, z: entry.pos_z}),
    o.bbox_center = point({x: entry.bbox_x, y: entry.bbox_y, z: entry.bbox_z}),
    o.bbox_dim = point({x: entry.bbox_l, y: entry.bbox_w, z: entry.bbox_h}),
    o.class = entry.class, o.name = entry.name
"""

MOVE_OBJECTS = """
MATCH (:SimulationGraph {runId: $run_id})-[:HAS_OBJECT]->(o:Object)
UNWIND $moves AS move
WITH o, move WHERE o.nodeSymbol = move.symbol
SET o.bbox_center = point({
    x: o.bbox_center.x + (move.x - o.center.x),
    y: o.bbox_center.y + (move.y - o.center.y),
    z: o.bbox_center.z + (move.z - o.center.z)
}), o.center = point({x: move.x, y: move.y, z: move.z})
RETURN count(o) AS moved
"""

READ_GRAPH = """
MATCH (g:SimulationGraph {runId: $run_id})
OPTIONAL MATCH (g)-[state:HAS_OBJECT|HOLDS_OBJECT]->(o:Object)
RETURN g.snapshot AS snapshot,
       collect(o {.nodeId, .center, .bbox_center, .attachmentSources, .attachmentTargets,
                  held: type(state) = 'HOLDS_OBJECT'}) AS objects
"""

DELETE_OBJECTS = """
MATCH (:SimulationGraph {runId: $run_id})-[:HAS_OBJECT|HOLDS_OBJECT]->(o:Object)
DETACH DELETE o
"""


def initialize(db, run_id, graph, overrides):
    objects = []
    if graph.has_layer(spark_dsg.DsgLayers.OBJECTS):
        layer = graph.get_layer(spark_dsg.DsgLayers.OBJECTS)
        labels = graph.get_labelspace(spark_dsg.DsgLayers.OBJECTS)
        categories = labels.labels_to_names if labels else {}
        nodes = list(layer.nodes)
        names = {str(label): categories.get(label, str(label))
                 for label in {node.attributes.semantic_label for node in nodes}}
        objects = [dict(obj_to_dict(names, node), nodeId=str(node.id.value)) for node in nodes]

    known = {obj["nodeSymbol"] for obj in objects}
    moves = []
    for name, value in overrides.items():
        symbol = object_symbol(name).str(True)
        if symbol not in known:
            raise ValueError(f"initial_state.objects: {name} is absent from the DSG OBJECTS layer")
        x, y, z = xyz(value, name)
        moves.append({"symbol": symbol, "x": x, "y": y, "z": z})

    # Keep the layers and attributes outside Heracles' object schema intact.
    snapshot = bytearray(graph.to_binary(False))

    def import_graph(tx):
        tx.run("MERGE (g:SimulationGraph {runId: $run_id}) SET g.snapshot = $snapshot",
               run_id=run_id, snapshot=snapshot).consume()
        tx.run(DELETE_OBJECTS, run_id=run_id).consume()
        tx.run(IMPORT_OBJECTS, run_id=run_id, objects=objects).consume()
        if moves and tx.run(MOVE_OBJECTS, run_id=run_id, moves=moves).single()["moved"] != len(moves):
            raise RuntimeError("Heracles did not apply all initial object positions")

    with db.driver.session(database=db.db_name) as session:
        session.execute_write(import_graph)


def read_graph(db, run_id):
    records, _, _ = db.execute(READ_GRAPH, run_id=run_id)
    if len(records) != 1:
        raise RuntimeError(f"Expected one Heracles scene graph for {run_id}, found {len(records)}")
    record = records[0]
    graph = spark_dsg.DynamicSceneGraph.from_binary(bytes(record["snapshot"]))
    if record["objects"]:
        layer = graph.get_layer(spark_dsg.DsgLayers.OBJECTS)
        for obj in record["objects"]:
            node_id = int(obj["nodeId"])
            if obj["held"]:
                graph.remove_node(node_id)
                continue
            node = layer.get_node(node_id)
            attrs = node.attributes
            attrs.position = list(obj["center"])
            if attrs.bounding_box.is_valid():
                attrs.bounding_box.world_P_center = list(obj["bbox_center"])
            attachments = dict(zip(map(int, obj["attachmentSources"] or ()),
                                   map(int, obj["attachmentTargets"] or ()), strict=True))
            for source, target in attachments.items():
                if not graph.has_edge(node_id, target):
                    edge = graph.get_edge(node_id, source)
                    if not graph.insert_edge(target, node_id, edge.info):
                        raise RuntimeError(f"Could not attach object {node_id} to place {target}")
            for source in attachments.keys() - attachments.values():
                graph.remove_edge(node_id, source)
    return graph


def publish(db, run_id, frame, topic, frequency, reset_graph):
    node = Node("heracles_publisher", namespace=topic.rsplit("/", 1)[0])
    try:
        publisher = SnapshotPublisher(node, topic, frame)

        def update():
            graph = read_graph(db, run_id)
            publisher.publish(graph.to_binary(False))

        def reset(_request, response):
            try:
                reset_graph()
                update()
                response.success = True
                response.message = str(publisher.message.sequence_number)
            except Exception as error:
                response.message = str(error)
                node.get_logger().error(f"Heracles reset failed: {error}")
            return response

        subscribers = 0

        def publish_to_new_subscribers():
            nonlocal subscribers
            count = publisher.publisher.get_subscription_count()
            if count > subscribers:
                # Hydra's ROS source uses volatile durability.
                publisher.publish(bytes(publisher.message.layer_contents))
            subscribers = count

        update()
        node.create_service(Trigger, f"{topic}/reset", reset)
        node.create_timer(1.0 / frequency, update)
        node.create_timer(0.1, publish_to_new_subscribers)
        print(f"Publishing Heracles graph {run_id} on {topic} at {frequency:g} Hz", flush=True)
        rclpy.spin(node)
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("checksum")
    parser.add_argument("run_id")
    parser.add_argument("frame")
    parser.add_argument("topic")
    args = parser.parse_args()
    try:
        frequency = float(os.environ.get("HERACLES_PUBLISH_HZ", "1"))
    except ValueError:
        parser.error("HERACLES_PUBLISH_HZ must be a number")
    period = 1.0 / frequency if isfinite(frequency) and frequency > 0 else 0.0
    if not 1e-9 <= period < 2**63 / 1e9:
        parser.error("HERACLES_PUBLISH_HZ must specify a positive frequency supported by the ROS timer")

    scenario = load_yaml(args.scenario)
    graph, checksum = load_snapshot(Path(scenario["dsg"]))
    if checksum != args.checksum:
        raise RuntimeError("DSG changed between scenario validation and Heracles import")
    auth = (os.environ["HERACLES_NEO4J_USERNAME"], os.environ["HERACLES_NEO4J_PASSWORD"])
    rclpy.init(args=[])
    try:
        with Neo4jWrapper(os.environ["HERACLES_NEO4J_URI"], auth) as db:
            try:
                def reset_graph():
                    initialize(db, args.run_id, graph, scenario["initial_state"].get("objects", {}))

                reset_graph()
                publish(db, args.run_id, args.frame, args.topic, frequency, reset_graph)
            finally:
                db.execute("MATCH (g:SimulationGraph {runId: $run_id}) "
                           "OPTIONAL MATCH (g)-[:HAS_OBJECT|HOLDS_OBJECT]->(o:Object) "
                           "DETACH DELETE o WITH DISTINCT g DETACH DELETE g",
                           run_id=args.run_id)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
