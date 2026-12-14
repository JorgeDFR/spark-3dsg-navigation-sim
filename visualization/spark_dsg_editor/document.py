"""Edit objects in memory and save Spark-DSG snapshots with their embedded mesh."""

from dataclasses import dataclass, replace
from math import dist, isfinite
from pathlib import Path
from tempfile import TemporaryDirectory

import spark_dsg
from scipy.spatial.transform import Rotation

from .geometry import Box, IDENTITY

UNLABELED = spark_dsg.SemanticNodeAttributes.NO_SEMANTIC_LABEL
SYMBOL_LIMIT = 2**56


@dataclass(frozen=True)
class SceneObject:
    position: tuple[float, float, float]
    box: Box | None
    label: int


def read_box(native):
    if not native.is_valid():
        return None
    box = Box(tuple(map(float, native.world_P_center)), tuple(map(float, native.dimensions)))
    if native.has_rotation():
        try:
            box = replace(box, orientation=tuple(Rotation.from_matrix(native.world_R_center).as_quat()))
        except ValueError:
            return None
    return box if box.valid() else None


class GraphDocument:
    def __init__(self, path: Path):
        self.graph = spark_dsg.DynamicSceneGraph.load(path)
        if self.graph is None:
            raise ValueError(f"{path}: could not load a Spark-DSG snapshot")
        layer = self.graph.get_layer("OBJECTS") if self.graph.has_layer("OBJECTS") else None
        self.labels = dict(self.graph.get_labelspace("OBJECTS").labels_to_names) if layer is not None else {}
        self.objects = {}
        self.skipped = 0
        self.next_id = 0
        for node in layer.nodes if layer is not None else ():
            attrs = node.attributes
            if node.id.category == "O":
                self.next_id = max(self.next_id, node.id.category_id + 1)
            if not isinstance(attrs, spark_dsg.SemanticNodeAttributes):
                self.skipped += 1
                continue
            position = tuple(map(float, attrs.position))
            box = read_box(attrs.bounding_box)
            if box is None and not all(map(isfinite, position)):
                self.skipped += 1
                continue
            self.objects[node.id.value] = SceneObject(position, box, attrs.semantic_label)
        self.next_id %= SYMBOL_LIMIT
        self.original = self.objects.copy()
        self.history = []

    @property
    def has_mesh(self):
        return self.graph.has_mesh() and self.graph.mesh.num_faces() > 0

    def label_name(self, label):
        return "Unlabeled" if label == UNLABELED else self.labels.get(label, f"Label {label}")

    def add(self, center):
        obj = SceneObject(center, Box(center, (0.5, 0.5, 0.5)), UNLABELED)
        for _ in range(SYMBOL_LIMIT):
            node_id = spark_dsg.NodeSymbol("O", self.next_id).value
            self.next_id = (self.next_id + 1) % SYMBOL_LIMIT
            if node_id not in self.objects and not self.graph.has_node(node_id):
                self.set_object(node_id, obj)
                return node_id
        raise ValueError("No unused object IDs are available")

    def relabel(self, node_id, label):
        if label != UNLABELED and label not in self.labels:
            raise ValueError(f"Unknown object label {label}")
        self.set_object(node_id, replace(self.objects[node_id], label=label))

    def delete(self, node_id):
        self.history.append((node_id, self.objects.pop(node_id)))

    def set_object(self, node_id, value):
        if value.box is not None and not value.box.valid():
            raise ValueError("The bounding box needs a finite pose and positive dimensions")
        previous = self.objects.get(node_id)
        if previous != value:
            self.history.append((node_id, previous))
            self.objects[node_id] = value

    def undo(self):
        if self.history:
            node_id, previous = self.history.pop()
            if previous is None:
                del self.objects[node_id]
            else:
                self.objects[node_id] = previous
            return node_id
        return None

    def save(self, destination: Path):
        graph = self.graph.clone()
        if not graph.has_layer("OBJECTS") and self.objects:
            key = spark_dsg.DsgLayers.name_to_layer_id("OBJECTS")
            graph.add_layer(key.layer, key.partition, "OBJECTS")
        for node_id in self.original.keys() - self.objects.keys():
            if not graph.remove_node(node_id):
                raise ValueError(f"Could not remove {spark_dsg.NodeSymbol(node_id)} from OBJECTS")

        places = []
        for layer in ("PLACES", "MESH_PLACES"):
            if graph.has_layer(layer):
                for node in graph.get_layer(layer).nodes:
                    position = tuple(map(float, node.attributes.position))
                    if all(map(isfinite, position)):
                        places.append((node.id.value, position))
            if places:
                break

        for node_id, value in self.objects.items():
            original = self.original.get(node_id)
            if original == value:
                continue
            box = value.box
            if original is not None:
                attrs = graph.get_node(node_id).attributes
                kind = attrs.bounding_box.type
            else:
                attrs = spark_dsg.ObjectNodeAttributes()
                attrs.position = box.center
                attrs.name = self.labels.get(value.label, "object")
                kind = spark_dsg.BoundingBoxType.AABB
            attrs.semantic_label = value.label
            if box is not None and (original is None or original.box != box):
                if kind == spark_dsg.BoundingBoxType.AABB and box.orientation != IDENTITY:
                    kind = spark_dsg.BoundingBoxType.RAABB
                attrs.bounding_box = spark_dsg.BoundingBox(kind, box.size, box.center, box.rotation.as_matrix())
            if original is None:
                if not graph.add_node("OBJECTS", node_id, attrs):
                    raise ValueError(f"Could not add {spark_dsg.NodeSymbol(node_id)} to OBJECTS")
                if places:
                    parent, _ = min(places, key=lambda place: (dist(box.center, place[1]), place[0]))
                    if not graph.insert_edge(parent, node_id):
                        raise ValueError(f"Could not attach {spark_dsg.NodeSymbol(node_id)} to its nearest place")

        with TemporaryDirectory(prefix=".saving-", dir=destination.parent) as temp:
            staged = Path(temp) / destination.name
            graph.save(staged, include_mesh=True)
            staged.replace(destination)
