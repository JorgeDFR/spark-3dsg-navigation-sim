"""Publish real, immutable Spark-DSG full updates on the Hydra wire type."""

import argparse
import json
import re
from array import array
from pathlib import Path

from ..io.graph_io import apply_world_navigation, load_snapshot, summarize, validate_world_binding
from ..io.scenario_schema import MESH_NAVIGATION, InputError, load_yaml, load_world


class SnapshotPublisher:
    def __init__(self, node, topic: str, frame: str):
        from hydra_msgs.msg import DsgUpdate
        from rclpy.qos import DurabilityPolicy, QoSProfile

        self.node = node
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(DsgUpdate, topic, qos)
        self.message = DsgUpdate(full_update=True)
        self.message.header.frame_id = frame

    def publish(self, payload: bytes):
        self.message.layer_contents = array("B", payload)
        self.message.header.stamp = self.node.get_clock().now().to_msg()
        self.message.sequence_number += 1
        self.publisher.publish(self.message)


def publish(graph, frame: str, topic: str) -> None:
    import rclpy
    from rclpy.node import Node

    rclpy.init(args=[])
    node = Node("graph_snapshot", namespace=f"/{frame.split('/')[0]}")
    try:
        snapshots = SnapshotPublisher(node, topic, frame)
        payload = graph.to_binary(False)

        def send():
            snapshots.publish(payload)

        node.create_timer(1.0, send)
        send()
        node.get_logger().info(f"Published first DSG snapshot on {topic}")
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("inspect", "publish"))
    parser.add_argument("dsg", type=Path)
    parser.add_argument("--frame")
    parser.add_argument("--topic", help="default is /<robot>/sim/graph")
    parser.add_argument("--world", type=Path, help="validate DSG bindings and apply mesh-aware navigation")
    parser.add_argument("--layer", default="PLACES", choices=("PLACES", "MESH_PLACES"))
    args = parser.parse_args(argv)
    try:
        graph, checksum = load_snapshot(args.dsg)
        if args.world:
            world_data = load_yaml(args.world)
            world = load_world(world_data)
            if world_data["navigation"]["source"] == MESH_NAVIGATION:
                apply_world_navigation(graph, world_data, checksum)
            else:
                validate_world_binding(graph, world_data, args.layer)
            if args.frame and world.frame != args.frame:
                raise InputError("--frame does not match the bound world")
        if args.command == "publish" and not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]*/map", args.frame or ""):
            raise InputError("publish requires --frame <robot>/map")
    except (InputError, OSError, ImportError) as error:
        parser.error(str(error))

    print(json.dumps({"sha256": checksum, **summarize(graph)}, sort_keys=True), flush=True)
    if args.command == "publish":
        publish(graph, args.frame, args.topic or f"/{args.frame.split('/')[0]}/sim/graph")


if __name__ == "__main__":
    main()
