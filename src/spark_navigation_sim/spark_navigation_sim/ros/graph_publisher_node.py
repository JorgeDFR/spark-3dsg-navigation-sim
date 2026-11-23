"""Publish real, immutable Spark-DSG full updates on the Hydra wire type."""

import argparse
import json
import re
from array import array
from pathlib import Path

from ..io.graph_io import load_snapshot, summarize, validate_world_binding
from ..io.scenario_schema import InputError, load_yaml, load_world


def publish(graph, frame: str, topic: str) -> None:
    import rclpy
    from hydra_msgs.msg import DsgUpdate
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile

    rclpy.init(args=[])
    node = Node("graph_snapshot", namespace=f"/{frame.split('/')[0]}")
    try:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = node.create_publisher(DsgUpdate, topic, qos)
        msg = DsgUpdate(full_update=True)
        msg.header.frame_id = frame
        msg.layer_contents = array("B", graph.to_binary(False))

        def send():
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.sequence_number += 1
            publisher.publish(msg)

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
    parser.add_argument("--world", type=Path, help="validate the world's explicit DSG bindings")
    parser.add_argument("--layer", default="PLACES", choices=("PLACES", "MESH_PLACES"))
    args = parser.parse_args(argv)
    try:
        graph, checksum = load_snapshot(args.dsg)
        if args.world:
            world_data = load_yaml(args.world)
            validate_world_binding(graph, world_data, args.layer)
            if args.frame and load_world(world_data).frame != args.frame:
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
