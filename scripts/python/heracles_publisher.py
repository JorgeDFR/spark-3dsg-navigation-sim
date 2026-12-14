# SPDX-License-Identifier: Apache-2.0 OR GPL-3.0-only
"""Publish a local Spark-DSG snapshot with current Heracles object state."""

import argparse
import os
import socket
from math import cos, isfinite, sin
from pathlib import Path
from urllib.parse import urlsplit

import rclpy
import spark_dsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from spark_navigation_sim.io.graph_io import apply_object_positions, apply_world_navigation, load_snapshot
from spark_navigation_sim.io.heracles_scene import (
    CLEAR_SCENE, HELD_OBJECT_PLANNING, LAYERS, OBJECT_PLANNING, POSE, database, point_map, replace_scene,
    set_planning_metadata,
)
from spark_navigation_sim.io.scenario_schema import (
    load_yaml,
    normalize_initial_state,
    resolve_object_interaction_flags,
)
from spark_navigation_sim.ros.graph_publisher_node import SnapshotPublisher

READ_OBJECTS = """
MATCH (o:Object)
OPTIONAL MATCH (p:Place|MeshPlace)-[:CONTAINS]->(o)
RETURN o.nodeSymbol AS symbol, o.center AS center, o.bbox_center AS bbox,
       collect(DISTINCT p.nodeSymbol) AS parents,
       o[$suspicious] AS suspicious, o[$manipulable] AS manipulable,
       EXISTS { MATCH (:Robot)-[:HOLDS]->(o) } AS held
"""


def symbol_id(symbol):
    return spark_dsg.NodeSymbol(symbol[0], int(symbol[1:])).value


def read_graph(db, snapshot):
    graph = spark_dsg.DynamicSceneGraph.from_binary(snapshot)
    records, _, _ = db.execute_query(
        READ_OBJECTS, database_="neo4j", suspicious="suspicious", manipulable="manipulable",
    )
    if not graph.has_layer("OBJECTS"):
        return graph
    objects = graph.get_layer("OBJECTS")
    places = [graph.get_layer(name) for name in ("PLACES", "MESH_PLACES") if graph.has_layer(name)]
    held_planning = {}
    for row in records:
        node_id = symbol_id(row["symbol"])
        node = objects.find_node(node_id)
        if node is None:
            continue
        flags = {}
        for key in ("suspicious", "manipulable"):
            value = row[key]
            if value is not None:
                if type(value) is not bool:
                    raise ValueError(f"Neo4j object {row['symbol']}.{key}: expected a boolean")
                flags[key] = value
        if row["held"]:
            held_planning[row["symbol"]] = flags
            graph.remove_node(node_id)
            continue
        attrs = node.attributes
        set_planning_metadata(attrs.metadata, OBJECT_PLANNING, flags)
        if row["center"] is not None:
            attrs.position = list(row["center"])
        if row["bbox"] is not None and attrs.bounding_box.is_valid():
            attrs.bounding_box.world_P_center = list(row["bbox"])
        desired = {symbol_id(parent) for parent in row["parents"]}
        parents = set(node.parents())
        allowed = {parent for parent in parents if any(layer.find_node(parent) is not None for layer in places)}
        for target in sorted(desired - allowed):
            layer = next((layer for layer in places if layer.find_node(target) is not None), None)
            if layer is None:
                continue
            source = next((parent for parent in sorted(allowed) if layer.find_node(parent) is not None), None)
            info = graph.get_edge(node_id, source).info if source is not None else spark_dsg.EdgeAttributes()
            if not graph.insert_edge(target, node_id, info):
                raise RuntimeError(f"Could not attach object {row['symbol']} to {target}")
        for source in allowed - desired:
            graph.remove_edge(node_id, source)
    set_planning_metadata(graph.metadata, HELD_OBJECT_PLANNING, held_planning)
    return graph


def publish(db, snapshot, robot, frame, topic, frequency, reset_graph, *, chat=False):
    node = Node("heracles_publisher", namespace=topic.rsplit("/", 1)[0])
    try:
        publisher = SnapshotPublisher(node, topic, frame)

        transforms = Buffer()
        listener = TransformListener(transforms, node)
        last_pose = None

        def update():
            nonlocal last_pose
            try:
                transform = transforms.lookup_transform(frame, f"{robot}/base_link", Time()).transform
            except TransformException:
                transform = None
            if transform is not None:
                t, q = transform.translation, transform.rotation
                pose = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
                if pose != last_pose:
                    db.execute_query(POSE, database_="neo4j", name=robot, position=point_map(pose[:3]),
                                     qx=q.x, qy=q.y, qz=q.z, qw=q.w)
                    last_pose = pose
            publisher.publish(read_graph(db, snapshot).to_binary(False))

        def refresh(_request, response):
            try:
                update()
                response.success = True
                response.message = str(publisher.message.sequence_number)
            except Exception as error:
                response.message = str(error)
                node.get_logger().error(f"Heracles refresh failed: {error}")
            return response

        def reset(_request, response):
            nonlocal last_pose
            try:
                reset_graph()
                last_pose = None
                publisher.publish(read_graph(db, snapshot).to_binary(False))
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
        if chat:
            node.create_service(Trigger, f"{topic}/refresh", refresh)
        node.create_timer(1.0 / frequency, update)
        node.create_timer(0.1, publish_to_new_subscribers)
        print(f"Publishing Heracles graph on {topic} at {frequency:g} Hz", flush=True)
        rclpy.spin(node)
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("checksum")
    parser.add_argument("robot")
    parser.add_argument("start_z", type=float)
    parser.add_argument("frame")
    parser.add_argument("topic")
    parser.add_argument("--world", type=Path)
    parser.add_argument("--chat", action="store_true")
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
    if args.world is not None:
        apply_world_navigation(graph, load_yaml(args.world), checksum)
    initial_state = normalize_initial_state(scenario["initial_state"])
    object_planning = resolve_object_interaction_flags(initial_state.get("object_interaction_flags", []), graph)
    apply_object_positions(graph, initial_state.get("object_positions", {}))
    snapshot = graph.to_binary(False)
    start = initial_state["robot_pose"]
    pose = {"name": args.robot, "position": {"x": start["x"], "y": start["y"], "z": args.start_z},
            "qx": 0.0, "qy": 0.0, "qz": sin(start["yaw"] / 2), "qw": cos(start["yaw"] / 2)}
    # All simulator services use host networking. Claim the loopback Bolt port for
    # this session even when callers choose different output directories or ROS domains.
    port = urlsplit(os.environ["HERACLES_NEO4J_URI"]).port or 7687
    rclpy.init(args=[])
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as lock, database() as db:
            try:
                lock.bind(f"\0spark-heracles-{port}")
            except OSError as error:
                raise RuntimeError(f"Could not claim the dedicated simulator Bolt port {port}: {error}") from error
            if os.getenv("HERACLES_TEMPORARY_SIDECAR") != "1":
                rows, _, _ = db.execute_query("MATCH (n) RETURN n LIMIT 1", database_="neo4j")
                if rows:
                    raise RuntimeError("Refusing to overwrite a nonempty Neo4j database outside the simulator sidecar")
            for label, _ in LAYERS.values():
                db.execute_query(f"CREATE INDEX IF NOT EXISTS FOR (n:{label}) ON (n.nodeSymbol)",
                                 database_="neo4j")
            db.execute_query("CREATE INDEX IF NOT EXISTS FOR (n:Robot) ON (n.name)", database_="neo4j")

            def reset_graph():
                replace_scene(db, spark_dsg.DynamicSceneGraph.from_binary(snapshot), pose,
                              object_planning=object_planning)

            try:
                reset_graph()
                publish(db, snapshot, args.robot, args.frame, args.topic, frequency, reset_graph, chat=args.chat)
            finally:
                db.execute_query(CLEAR_SCENE, database_="neo4j")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
