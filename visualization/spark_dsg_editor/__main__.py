"""Open a saved Spark-DSG in the standalone RViz object editor."""

import argparse
import os
import signal
import subprocess
from contextlib import ExitStack, contextmanager
from datetime import datetime, timezone
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.executors import ExternalShutdownException

from .document import GraphDocument
from .editor import FRAME, GraphEditor

OUTPUT = Path("/home/spark/output/dsg-editor")


def overview(document):
    if document.has_mesh:
        coordinates = document.graph.mesh.get_vertices()[:3].T
    else:
        coordinates = np.array([obj.box.center if obj.box is not None else obj.position
                                for obj in document.objects.values()])
    coordinates = coordinates[np.isfinite(coordinates).all(axis=1)]
    if not len(coordinates):
        raise ValueError("The scene contains no finite mesh vertices or object centers")
    lower, upper = coordinates.min(axis=0), coordinates.max(axis=0)
    focal = (lower + upper) / 2
    distance = max(6.0, float(np.linalg.norm(upper - lower)) * 0.90)
    return {"Focal Point": dict(zip("XYZ", map(float, focal))), "Distance": distance, "Pitch": 1.35, "Yaw": 1.57}


def rviz_config(directory, namespace, document):
    default = Path(get_package_share_directory("rviz_common")) / "default.rviz"
    config = yaml.safe_load(default.read_text())
    manager = config["Visualization Manager"]
    manager["Global Options"]["Fixed Frame"] = FRAME
    manager["Views"]["Current"].update(overview(document))
    manager["Tools"] = [
        {"Class": "rviz_default_plugins/Interact", "Hide Inactive Objects": False},
        {"Class": "rviz_default_plugins/MoveCamera"},
        {"Class": "rviz_default_plugins/FocusCamera"},
        {"Class": "rviz_default_plugins/PublishPoint", "Single click": True, "Topic": f"{namespace}/add_object"},
    ]
    displays = []
    for name, topic, kind in (
        ("Scene mesh", "surface/mesh", "kimera_pgmo_rviz/MeshDisplay"),
        ("Object bounding boxes", "boxes", "rviz_default_plugins/Marker"),
        ("Selected bounding box", "selected_box", "rviz_default_plugins/Marker"),
        ("Object labels and IDs", "object_labels", "rviz_default_plugins/MarkerArray"),
    ):
        if topic == "surface/mesh" and not document.has_mesh:
            continue
        display = {
            "Class": kind, "Name": name, "Enabled": True, "Value": True,
            "Topic": {"Value": f"{namespace}/{topic}", "Durability Policy": "Transient Local",
                      "Reliability Policy": "Reliable", "History Policy": "Keep Last", "Depth": 1},
        }
        if topic == "surface/mesh":
            display.update({"Cull Backfaces": True, "Enable Lighting": True, "Toggle Visibility All": True})
        displays.append(display)
    displays.append({
        "Class": "rviz_default_plugins/InteractiveMarkers", "Name": "Object edit handles",
        "Enabled": True, "Value": True,
        "Interactive Markers Namespace": f"{namespace}/handles",
    })
    manager["Displays"] = displays
    path = directory / "editor.rviz"
    path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return path


def mesh_command(source, directory, namespace):
    config = directory / "mesh.yaml"
    config.write_text(yaml.safe_dump({
        "glog_verbosity": 0,
        "glog_level": 1,
        "loop_period_s": 1.0,
        "graph": {"type": "GraphFromFile", "frame_id": FRAME, "filepath": str(source)},
        "plugins": {"mesh": {"type": "MeshPlugin", "min_mesh_separation_s": 1.0, "coloring": {"type": ""}}},
        "renderer": {},
    }), encoding="utf-8")
    program = Path(get_package_prefix("hydra_visualizer")) / "lib/hydra_visualizer/hydra_visualizer_node"
    return [str(program), "--config-utilities-file", str(config), "--ros-args",
            "-r", f"__ns:={namespace}", "-r", "__node:=surface", "--log-level", "warn"]


@contextmanager
def running(command, directory):
    runtime = directory / "runtime"
    runtime.mkdir(mode=0o700, exist_ok=True)
    env = dict(os.environ, ROS_LOG_DIR=str(directory), XDG_CONFIG_HOME=str(directory),
               XDG_CACHE_HOME=str(directory / "cache"), XDG_DATA_HOME=str(directory / "data"),
               XDG_STATE_HOME=str(directory / "state"), XDG_RUNTIME_DIR=str(runtime))
    process = subprocess.Popen(command, env=env, start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            # Hydra installs glog's SIGTERM handler. SIGINT lets ROS shut down cleanly.
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def run_editor(source, directory, destination, namespace):
    document = GraphDocument(source)
    if not document.has_mesh and not document.objects:
        raise ValueError("The graph has no mesh or objects with a displayable position")
    config = rviz_config(directory, namespace, document)

    rclpy.init(args=[])
    try:
        with ExitStack() as stack:
            stack.callback(rclpy.try_shutdown)
            node = GraphEditor(namespace, document, destination)
            stack.callback(node.destroy_node)
            stack.callback(node.server.shutdown)
            surface = None
            if document.has_mesh:
                surface = stack.enter_context(running(mesh_command(source, directory, namespace), directory))
            rviz = stack.enter_context(running(["rviz2", "-d", str(config), "--ros-args", "--log-level", "warn"],
                                               directory))
            print("Use Interact to edit objects or Publish Point to place a new object.", flush=True)
            if document.skipped:
                node.get_logger().warning(
                    f"Skipped {document.skipped} objects without semantic attributes or a usable position."
                )

            while rclpy.ok() and rviz.poll() is None:
                if surface is not None and surface.poll() is not None:
                    raise RuntimeError(f"Scene mesh visualizer exited with status {surface.returncode}")
                rclpy.spin_once(node, timeout_sec=0.1)
            if rviz.returncode:
                raise RuntimeError(f"RViz exited with status {rviz.returncode}")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="path to a saved Spark-DSG inside the container")
    args = parser.parse_args()
    try:
        source = args.source.resolve(strict=True)
        if not source.is_file():
            raise ValueError(f"{source}: expected a graph file")
        # A session owns one output file, including when its source is a previous edit.
        token = uuid4().hex[:8]
        date = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
        OUTPUT.mkdir(parents=True, exist_ok=True)
        destination = OUTPUT / f"{source.stem[:160]}_edited_{date}_{token}.json"
        with TemporaryDirectory(prefix=".session-", dir=OUTPUT) as temp:
            os.environ["ROS_LOG_DIR"] = temp
            run_editor(source, Path(temp), destination, f"/dsg_editor_{token}")
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"Could not run graph editor: {error}\n")


if __name__ == "__main__":
    main()
