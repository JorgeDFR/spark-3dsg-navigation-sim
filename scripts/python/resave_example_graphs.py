"""Resave the two bundled graphs using the installed Spark-DSG encoding."""

import json
from pathlib import Path
from shutil import copy2, rmtree
from tempfile import TemporaryDirectory, mkdtemp

import spark_dsg

INPUT = Path("/home/spark/data/scenes/examples")
OUTPUT = Path("/home/spark/output")
FILES = (
    "mit_courtyard_ade20k_full_dsg_with_mesh.json",
    "uhumans2_office_ade20k_full_dsg_with_mesh.json",
)


def topology(graph):
    return (
        graph.num_layers(),
        graph.layer_names,
        graph.node_lookup,
        {(edge.source, edge.target) for edge in graph.edges},
    )


def resave(directory):
    for name in FILES:
        source = spark_dsg.DynamicSceneGraph.load(INPUT / name)
        if not source.has_mesh():
            raise RuntimeError(f"{name}: expected an embedded mesh")
        destination = directory / name
        source.save(destination, include_mesh=True)
        updated = spark_dsg.DynamicSceneGraph.load(destination)
        if topology(source) != topology(updated):
            raise RuntimeError(f"{name}: layer or topology changed after reloading")
        if not updated.has_mesh() or source.mesh.to_binary() != updated.mesh.to_binary():
            raise RuntimeError(f"{name}: embedded mesh changed after reloading")
        with destination.open(encoding="utf-8") as stream:
            header = json.load(stream)["SPARK_DSG_header"]
        if header["version"] != {"major": 1, "minor": 1, "patch": 5}:
            raise RuntimeError(f"{name}: unexpected encoding {header}")


def main():
    with TemporaryDirectory(prefix="dsg-resave-") as scratch:
        directory = Path(scratch)
        resave(directory)
        staging = Path(mkdtemp(prefix="dsg_resave__", dir=OUTPUT))
        try:
            for name in FILES:
                copy2(directory / name, staging / name)
        except OSError:
            rmtree(staging)
            raise
        print(staging)


if __name__ == "__main__":
    main()
