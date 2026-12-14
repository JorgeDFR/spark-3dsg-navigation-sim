"""Editable drafts for the RViz Scenario Editor."""

import os
import re
from copy import deepcopy
from dataclasses import replace
from math import ceil, dist
from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml

from ..domain.motion import STEP
from .graph_io import read_snapshot_json, snapshot_label_names, validate_navigation_source
from .scenario_schema import (
    InputError, apply_initial_state, fields, identifier, load_events, load_scenario, load_world, load_yaml,
    number, read_run_settings, resolve_interaction_rules, world_generation_options, xyz,
)
from .world_generation import generate_snapshot, node_name, read_layer

PREDICATES = {
    "at-place": ("place",), "at-object": ("object",), "in-region": ("region",),
    "visited-place": ("place",), "visited-object": ("object",), "visited-region": ("region",),
    "object-in-place": ("object", "place"), "suspicious": ("object",), "holding": ("object",),
    "hand-full": (),
}
FINISH = {"at-place", "at-object", "in-region"}


def read_expression(goal):
    tokens = iter(re.findall(r"[()]|[^()\s]+", re.sub(r";[^\n]*", "", goal.lower())))

    def expression(token):
        if token != "(":
            if token == ")":
                raise ValueError("unexpected closing parenthesis")
            return token
        term = []
        for child in tokens:
            if child == ")":
                return term
            term.append(expression(child))
        raise ValueError("unclosed expression")

    try:
        root = expression(next(tokens))
        if not isinstance(root, list) or not root or next(tokens, None) is not None:
            raise ValueError("expected one goal expression")
        return root
    except (StopIteration, ValueError, RecursionError) as error:
        raise InputError("PDDL goal must be one balanced expression") from error


def parse_clauses(goal):
    """Return editable conjunctions. Other PDDL expressions are preserved as written."""
    try:
        root = read_expression(goal)
    except InputError:
        return None
    clauses = root[1:] if root[0] == "and" else [root]
    for clause in clauses:
        if not isinstance(clause, list) or not clause:
            return None
        atom = clause[1] if clause[0] == "not" and len(clause) == 2 else clause
        if (not isinstance(atom, list) or not atom or any(not isinstance(value, str) for value in atom)
                or atom[0] not in PREDICATES or len(atom) != 1 + len(PREDICATES[atom[0]])):
            return None
    return [format_expression(clause) for clause in clauses]


def format_expression(term):
    if isinstance(term, str):
        return term
    return "(" + " ".join(map(format_expression, term)) + ")"


def validate_clauses(clauses, symbols):
    if not clauses:
        raise InputError("Add at least one goal clause")
    seen, finishes, held = {}, [], []
    destinations = {}
    for clause in clauses:
        negative = clause.startswith("(not ")
        predicate, *args = re.findall(r"[^()\s]+", clause)[int(negative):]
        for argument, layer in zip(args, PREDICATES[predicate]):
            if argument not in symbols[layer]:
                raise InputError(f"{argument} is not a selectable {layer}")
        key = (predicate, *args)
        if key in seen and seen[key] != negative:
            raise InputError(f"Conflicting requirements for ({' '.join(key)})")
        seen[key] = negative
        if negative:
            continue
        if predicate in FINISH:
            finishes.append(key)
        elif predicate == "object-in-place":
            obj, place = args
            if obj in destinations and destinations[obj] != place:
                raise InputError(f"Choose only one destination for {obj}")
            destinations[obj] = place
        elif predicate == "holding":
            held.append(args[0])
    if len(set(finishes)) > 1:
        raise InputError("Choose only one positive robot finish condition")
    if len(set(held)) > 1 or (held and seen.get(("hand-full",))) or set(held) & destinations.keys():
        raise InputError("Conflicting requirements for the gripper")
    return destinations


def xyz_dict(point):
    return dict(zip(("x", "y", "z"), point))


class ScenarioDraft:
    def __init__(self, *, dsg=None, scenario=None, chat=False, world_generation=None):
        self.source = Path(scenario).resolve() if scenario is not None else None
        self.source_contents = self.source.read_bytes() if self.source else None
        if self.source:
            data = load_yaml(self.source)
            chat = "pddl_goal" not in data and "actions" not in data
        self.chat = chat
        config = load_scenario(self.source, chat=self.chat) if self.source else None
        self.scripted = config is not None and "actions" in config.data
        if self.source and self.source.read_bytes() != self.source_contents:
            raise InputError("Scenario changed while opening it")
        self.graph_path = config.graph_path if config else Path(dsg).resolve()
        snapshot, self.checksum = read_snapshot_json(self.graph_path)
        if config and config.graph_checksum != self.checksum:
            raise InputError("Scene graph changed while opening the scenario")
        generation = world_generation or {}
        self.original_world = config.base_world_data if config else generate_snapshot(
            snapshot, self.checksum, **world_generation_options(generation)
        )
        self.object_sources = {}
        self.labels = {}
        object_layer = snapshot["layer_names"].get("OBJECTS")
        # Some snapshots alias AGENTS and OBJECTS to the same layer key.
        for node in snapshot["nodes"]:
            attributes = node["attributes"]
            if (not object_layer or node["layer"] != object_layer["layer"]
                    or node.get("partition", 0) != object_layer["partition"]
                    or attributes.get("type") not in ("ObjectNodeAttributes", "KhronosObjectAttributes")):
                continue
            name = node_name(node["id"]).lower()
            self.labels[name] = attributes.get("semantic_label")
            self.object_sources[name] = (tuple(attributes["position"]), attributes.get("bounding_box"))
        names = snapshot_label_names(snapshot, "OBJECTS")
        self.object_classes = {name: names.get(label) for name, label in self.labels.items()}
        self.class_names = sorted(set(names.values()))
        rooms = read_layer(snapshot, "ROOMS")
        self.regions = {node_name(key).lower(): value for key, value in rooms.items()}
        self.room_links = []
        for edge in snapshot["edges"]:
            a, b = edge["source"], edge["target"]
            if a in rooms:
                self.room_links.append((b, node_name(a).lower()))
            if b in rooms:
                self.room_links.append((a, node_name(b).lower()))
        if config:
            self.original = config.data
        else:
            self.set_world_data(self.original_world, self.original_world)
            self.original = self.blank()
            if generation:
                self.original["world_generation"] = generation
        self.reset()

    def set_world_data(self, base, resolved):
        world = load_world(resolved)
        validate_navigation_source(resolved, self.checksum)
        self.base_world, self.world_data, self.world = base, resolved, world
        self.objects = dict(world.objects) if self.scripted else {}
        self.boxes = []
        for name, (original, box) in self.object_sources.items():
            position = self.objects[name] = world.objects.get(name, original)
            if box and box["type"] == "AABB":
                shifted = [c + p - q for c, p, q in zip(box["world_P_center"], position, original)]
                self.boxes.append((name, shifted, box["dimensions"]))
        self.waypoints = {name: (*xy, self.world.elevations.get(name, 0.0))
                          for name, xy in self.world.waypoints.items() if self.world.neighbors(name)}
        self.names_by_xy = {xyz[:2]: name for name, xyz in self.waypoints.items()}
        self.names_by_place = {}
        self.places = {}
        for name, point_data in self.world_data["navigation"]["waypoints"].items():
            if name in self.waypoints and "dsg_node" in point_data:
                symbol = node_name(int(point_data["dsg_node"])).lower()
                self.places[symbol] = self.waypoints[name]
                self.names_by_place[symbol] = name
        self.room_waypoints = {name: set() for name in self.regions}
        place_nodes = {int(values["dsg_node"]): name for name, values in
                       self.world_data["navigation"]["waypoints"].items()
                       if name in self.waypoints and "dsg_node" in values}
        for node, room in self.room_links:
            if node in place_nodes:
                self.room_waypoints[room].add(place_nodes[node])
        self.symbols = {"place": self.places, "object": self.objects, "region": self.regions}

    def blank(self):
        for name, point in self.waypoints.items():
            if self.pose_warning(point) == "":
                break
        else:
            name, point = next(iter(self.waypoints.items()))
        data = {
            "schema_version": 1,
            "scenario_id": "new_scenario",
            "dsg": str(self.graph_path),
            "generate_world": True,
            "initial_state": {"robot_pose": {"x": point[0], "y": point[1], "yaw": 0.0}},
            "max_duration_s": 60,
        }
        if not self.chat:
            data["pddl_goal"] = "(and)"
        return data

    def reset(self):
        self.data = deepcopy(self.original)
        self.set_world_data(self.original_world, apply_initial_state(self.original_world, self.data["initial_state"]))

    @property
    def interaction_rules(self):
        return self.data["initial_state"].get("object_interaction_flags", [])

    def object_flags(self):
        resolved = resolve_interaction_rules(self.interaction_rules, self.object_classes, self.class_names)
        return {
            name: {"suspicious": label is None or not 0 <= label <= 40, "manipulable": True,
                   **resolved.get(name, {})}
            for name, label in self.labels.items()
        }

    def set_interaction_rule(self, kind, match, flags):
        if not self.chat and "pddl_goal" not in self.data:
            raise InputError("Interaction rules require a PDDL or chat scenario")
        fields(flags, "", "suspicious manipulable")
        candidate = {"type": kind, "match": match, "flags": flags}
        resolve_interaction_rules([candidate], self.object_classes, self.class_names)
        rules = [rule for rule in self.interaction_rules
                 if (rule["type"], rule["match"]) != (kind, match)]
        if flags:
            rules.append(candidate)
        if rules:
            self.data["initial_state"]["object_interaction_flags"] = rules
        else:
            self.data["initial_state"].pop("object_interaction_flags", None)

    def set_object_position(self, name, position):
        if name not in self.objects:
            raise InputError(f"Unknown object {name}")
        state = self.data["initial_state"]
        overrides = dict(state.get("object_positions", {}))
        if position is None:
            overrides.pop(name, None)
        else:
            overrides[name] = xyz_dict(xyz(position, name))
        updated = dict(state)
        if overrides:
            updated["object_positions"] = overrides
        else:
            updated.pop("object_positions", None)
        self.set_world_data(self.base_world, apply_initial_state(self.base_world, updated))
        self.data["initial_state"] = updated

    def set_world(self, *, path=None, generation=None):
        if path is None:
            generation = generation or {}
            snapshot, checksum = read_snapshot_json(self.graph_path)
            if checksum != self.checksum:
                raise InputError("Scene graph changed while editing the scenario")
            base = generate_snapshot(snapshot, checksum, **world_generation_options(generation))
            source = {"generate_world": True, "world_generation": generation}
        else:
            path = Path(path).resolve()
            base = load_yaml(path)
            source = {"world": str(path)}
        world = load_world(base)
        state = self.data["initial_state"]
        pose = state["robot_pose"]
        xy = (pose["x"], pose["y"])
        snapped = world.adjacent_segment(xy, xy) is None
        if snapped:
            x, y = min((world.waypoints[node] for edge in world.edges for node in edge),
                       key=lambda point: dist(xy, point))
            state = {**state, "robot_pose": {"x": x, "y": y, "yaw": pose["yaw"]}}
        self.set_world_data(base, apply_initial_state(base, state))
        for field in ("world", "generate_world", "world_generation"):
            self.data.pop(field, None)
        self.data.update(source, initial_state=state)
        return snapped

    @property
    def clauses(self):
        return parse_clauses(self.data["pddl_goal"]) if "pddl_goal" in self.data else None

    def set_clauses(self, clauses):
        if self.clauses is None:
            raise InputError("This scenario's goal is read-only in the clause editor")
        self.data["pddl_goal"] = clauses[0] if len(clauses) == 1 else f"(and{' ' if clauses else ''}{' '.join(clauses)})"

    def set_pose(self, x, y, yaw, *, snap=False):
        x, y, yaw = (number(value, f"start {axis}") for value, axis in zip((x, y, yaw), ("x", "y", "yaw")))
        if snap:
            x, y, _ = min(self.waypoints.values(), key=lambda p: dist((x, y), p[:2]))
        elif self.world.adjacent_segment((x, y), (x, y)) is None:
            raise InputError("Start must lie on a traversable edge. Use Snap to Waypoint for nearby coordinates.")
        self.data["initial_state"]["robot_pose"] = {"x": x, "y": y, "yaw": yaw}
        return self.pose_warning((x, y, self.world.elevation((x, y))))

    def pose_warning(self, point):
        x, y, z = point
        for name, (cx, cy, cz), (sx, sy, sz) in self.boxes:
            if (abs(z - cz) <= sz / 2 + 0.08
                    and abs(x - cx) < sx / 2 + self.world.robot.radius
                    and abs(y - cy) < sy / 2 + self.world.robot.radius):
                return f"Start footprint may overlap object box {name}"
        return ""

    def ordered_events(self, events):
        if any(type(event.get("tick")) is not int for event in events):
            raise InputError("Event time must use increments of 0.1 seconds")
        events = sorted(events, key=lambda event: event["tick"])
        load_events(events, self.world, ceil(self.data["max_duration_s"] / STEP))
        return events

    def set_events(self, events):
        self.data["events"] = self.ordered_events(events)

    def preview(self, tick, events=None):
        world = replace(self.world, obstacles={})
        raw = self.data.get("events", []) if events is None else events
        events = load_events(raw, self.world, ceil(self.data["max_duration_s"] / STEP))
        for event in events:
            if event.tick > tick:
                break
            world.apply(event)
        return world

    def validate_goal(self, clauses):
        destinations = validate_clauses(clauses, self.symbols)
        for obj, symbol in destinations.items():
            position = self.places[symbol]
            if self.objects[obj] == position:
                continue
            name = self.names_by_xy[position[:2]]
            if not any(dist(position, self.waypoints[other]) <= 0.75 for other in self.world.neighbors(name)):
                raise InputError(f"{symbol} has no adjacent placement stance within 0.75 m")
        self.validate_route(clauses)

    def goal_warnings(self, flags):
        warnings = []
        for clause in self.clauses or ():
            term = read_expression(clause)
            negative = term[0] == "not"
            predicate, *args = term[1] if negative else term
            if predicate == "suspicious" and negative and args[0] in flags and not flags[args[0]]["suspicious"]:
                warnings.append(f"{args[0]} starts clear, so its inspection goal is already satisfied.")
            if negative or predicate not in ("holding", "object-in-place") or args[0] not in flags:
                continue
            obj = args[0]
            if not flags[obj]["manipulable"]:
                if predicate == "object-in-place" and self.places:
                    anchor = min(self.places, key=lambda place: dist(self.objects[obj], self.places[place]))
                    if anchor == args[1]:
                        continue
                warnings.append(f"{obj} is marked non-manipulable, but the goal requires moving it.")
        return warnings

    def validate_route(self, clauses):
        forbidden, required = set(), []
        for clause in clauses:
            negative = clause.startswith("(not ")
            predicate, *args = re.findall(r"[^()\s]+", clause)[int(negative):]
            if predicate in ("at-place", "visited-place") and (not negative or predicate == "visited-place"):
                targets = {self.names_by_place[args[0]]}
            elif predicate in ("in-region", "visited-region") and (
                    not negative or predicate == "visited-region"):
                targets = self.room_waypoints[args[0]]
                if not targets:
                    raise InputError(f"{args[0]} has no bound traversal waypoint")
            elif predicate == "visited-object" and negative and self.places:
                object_position = self.objects[args[0]]
                anchor = min(self.places, key=lambda place: dist(object_position, self.places[place]))
                targets = {self.names_by_place[anchor]}
            else:
                continue
            if negative:
                forbidden.update(targets)
            else:
                required.append((args[0], targets))
        pose = self.data["initial_state"]["robot_pose"]
        xy = (pose["x"], pose["y"])
        if xy in self.names_by_xy:
            starts = {self.names_by_xy[xy]}
        else:
            starts = set(self.world.adjacent_segment(xy, xy) or ())
        if starts and starts <= forbidden:
            raise InputError("The start pose lies on a waypoint excluded by the goal")
        reachable, pending = set(), list(starts - forbidden)
        while pending:
            name = pending.pop()
            if name not in reachable:
                reachable.add(name)
                pending.extend(self.world.neighbors(name) - reachable - forbidden)
        for target, choices in required:
            if not choices & reachable:
                raise InputError(f"{target} is unreachable from the start after route exclusions")

    def validate(self):
        read_run_settings(self.data)
        self.object_flags()
        if "pddl_goal" in self.data:
            read_expression(self.data["pddl_goal"])
        if self.clauses is not None:
            self.validate_goal(self.clauses)
        load_world(apply_initial_state(self.base_world, self.data["initial_state"]))
        self.ordered_events(self.data.get("events", []))

    def export(self, directory: Path, *, overwrite=False):
        self.validate()
        name = identifier(self.data["scenario_id"], "scenario name")
        directory = directory.resolve()
        directory.mkdir(parents=True, exist_ok=True)
        target = directory / f"{name}.yaml"
        if overwrite and self.source != target:
            raise InputError("Open this file from the output directory before overwriting it")
        with NamedTemporaryFile(mode="w", encoding="utf-8", suffix=".yaml", dir=directory, delete=False) as stream:
            temp = Path(stream.name)
            try:
                yaml.safe_dump(self.data, stream, sort_keys=False)
                stream.flush()
                load_scenario(temp, chat=self.chat)
                if overwrite:
                    if target.read_bytes() != self.source_contents:
                        raise InputError("The file changed since it was opened. Reopen it or save a copy.")
                    os.replace(temp, target)
                else:
                    os.link(temp, target)
            except FileExistsError as error:
                raise InputError(f"{target} already exists. Choose another name or open it to save changes.") from error
            finally:
                temp.unlink(missing_ok=True)
        self.source = target
        self.source_contents = target.read_bytes()
        self.original = deepcopy(self.data)
        self.original_world = self.base_world
        return target
