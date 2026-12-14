"""Load versioned scenarios and reject unknown or ambiguous input."""

import re
from copy import deepcopy
from dataclasses import dataclass
from math import ceil, dist, isfinite
from pathlib import Path

import yaml

from ..domain.motion import STEP, Action, Plan
from ..domain.world import EPSILON, Obstacle, ObstacleEvent, Robot, World, edge_key, interior_crossing, on_segment


VISUALIZATIONS = ("none", "rviz")
PATH_FOLLOWERS = ("waypoint", "bezier", "bspline")
SIMULATORS = ("minimalist", "physics")
GENERATOR_MODES = ("mesh_aware", "legacy")
MESH_NAVIGATION = "dsg_mesh_clearance"


class InputError(ValueError):
    pass


def load_yaml(path: Path) -> dict:
    try:
        result = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise InputError(f"{path}: {error}") from error
    if not isinstance(result, dict):
        raise InputError(f"{path}: expected a YAML mapping")
    return result


def fields(data, required: str, optional: str = "") -> None:
    if not isinstance(data, dict):
        raise InputError(f"expected a mapping with fields {required}")
    missing = set(required.split()) - data.keys()
    extra = data.keys() - set((required + " " + optional).split())
    if missing or extra:
        raise InputError(f"missing fields {sorted(missing)}, unexpected fields {sorted(map(str, extra))}")


def number(value, label: str, minimum=None) -> float:
    try:
        valid = type(value) in (int, float) and isfinite(value)
    except OverflowError:
        valid = False
    if not valid:
        raise InputError(f"{label}: expected a finite number")
    if minimum is not None and value <= minimum:
        raise InputError(f"{label}: must be greater than {minimum}")
    return float(value)


def identifier(value, label: str) -> str:
    if not isinstance(value, str) or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_-]*", value):
        raise InputError(f"{label}: expected an identifier")
    return value


def integer(value, label: str, minimum: int) -> int:
    if type(value) is not int or value < minimum:
        raise InputError(f"{label}: expected an integer >= {minimum}")
    return value


def version(data: dict) -> None:
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise InputError("schema_version must be 1")


def items(value, label: str) -> list:
    if not isinstance(value, list):
        raise InputError(f"{label}: expected a list")
    return value


def xyz(value, label: str) -> tuple[float, float, float]:
    fields(value, "x y z")
    return tuple(number(value[axis], f"{label}.{axis}") for axis in ("x", "y", "z"))


def load_world(data: dict) -> World:
    fields(data, "schema_version world_id frame_id robot navigation", "objects")
    version(data)
    identifier(data["world_id"], "world_id")
    config = data["robot"]
    fields(config, "name max_linear_speed_mps max_angular_speed_radps goal_tolerance_m footprint_radius_m",
           "initial_pose")
    robot_name = identifier(config["name"], "robot name")
    radius = number(config["footprint_radius_m"], "footprint radius", 0)
    if data["frame_id"] != f"{robot_name}/map":
        raise InputError("world frame_id must be <robot>/map")
    if "-" in robot_name:
        raise InputError("robot name must be a valid ROS namespace token")
    nav = data["navigation"]
    fields(nav, "source waypoints edges", "certified_clearance_radius_m source_dsg_sha256")
    source = choice(nav["source"], "navigation.source", ("explicit_route_graph", "dsg_mesh_places", MESH_NAVIGATION))
    authored = source == "explicit_route_graph"
    if source == MESH_NAVIGATION:
        checksum = nav.get("source_dsg_sha256")
        if not isinstance(checksum, str) or not re.fullmatch(r"[a-f0-9]{64}", checksum):
            raise InputError("mesh-aware navigation needs the source DSG SHA-256")
        if "certified_clearance_radius_m" not in nav:
            raise InputError("mesh-aware navigation needs a certified clearance radius")
    elif "source_dsg_sha256" in nav:
        raise InputError("source_dsg_sha256 is only valid for mesh-aware navigation")
    clearance = None
    if source != "dsg_mesh_places" and "certified_clearance_radius_m" in nav:
        clearance = number(nav["certified_clearance_radius_m"], "clearance radius", 0)
        if clearance < radius:
            raise InputError("route graph clearance is smaller than the robot footprint")
        if source == MESH_NAVIGATION and clearance != radius:
            raise InputError("mesh-aware clearance must equal the generated footprint radius")
    elif "certified_clearance_radius_m" in nav:
        raise InputError("dsg_mesh_places uses idealized traversal")
    waypoints = {}
    elevations = {}
    used_xy = set()
    if not isinstance(nav["waypoints"], dict):
        raise InputError("waypoints must be a mapping")
    for name, point in nav["waypoints"].items():
        identifier(name, "waypoint")
        fields(point, "x y", "dsg_node z")
        xy = number(point["x"], f"{name}.x"), number(point["y"], f"{name}.y")
        if xy in used_xy or (authored and any(dist(xy, other) <= EPSILON for other in used_xy)):
            raise InputError(f"{name}: coincident waypoints")
        waypoints[name] = xy
        used_xy.add(xy)
        if "z" in point:
            elevations[name] = number(point["z"], f"{name}.z")
    edges = []
    used_edges = set()
    for raw in items(nav["edges"], "edges"):
        edge = read_edge(raw, waypoints)
        if edge in used_edges:
            raise InputError(f"duplicate edge {edge}")
        a, b = edge
        if authored and any(on_segment(point, waypoints[a], waypoints[b])
               for name, point in waypoints.items() if name not in edge):
            raise InputError(f"{edge}: split edge at intermediate waypoints")
        if authored:
            for c, d in edges:
                if interior_crossing(waypoints[a], waypoints[b], waypoints[c], waypoints[d]):
                    raise InputError(f"{edge} crosses {(c, d)}. Declare the junction as a waypoint")
        edges.append(edge)
        used_edges.add(edge)
    if not edges:
        raise InputError("world must contain a traversable edge")
    # World-only tools validate pose-free exports using an edge endpoint.
    default_x, default_y = waypoints[edges[0][0]]
    pose = config.get("initial_pose", {"x": default_x, "y": default_y, "yaw": 0.0})
    fields(pose, "x y yaw")
    robot = Robot(
        robot_name,
        (number(pose["x"], "initial x"), number(pose["y"], "initial y")),
        number(pose["yaw"], "initial yaw"),
        number(config["max_linear_speed_mps"], "linear speed", 0),
        number(config["max_angular_speed_radps"], "angular speed", 0),
        number(config["goal_tolerance_m"], "goal tolerance", 0),
        radius,
    )
    objects = data.get("objects", {})
    if not isinstance(objects, dict):
        raise InputError("objects must be a mapping")
    positions = {identifier(key, "object ID"): xyz(value, key) for key, value in objects.items()}
    world = World(data["frame_id"], robot, waypoints, tuple(edges), objects=positions, elevations=elevations,
                  certified_clearance_radius=clearance)
    if world.adjacent_segment(robot.initial, robot.initial) is None:
        raise InputError("initial pose must lie on a traversable edge")
    return world


def read_edge(raw, waypoints: dict) -> tuple[str, str]:
    if not isinstance(raw, list) or len(raw) != 2:
        raise InputError("edge must contain two waypoint names")
    a, b = (identifier(value, "edge endpoint") for value in raw)
    if a == b or a not in waypoints or b not in waypoints:
        raise InputError(f"invalid edge {raw}")
    return edge_key(a, b)


@dataclass(frozen=True)
class RunSettings:
    visualization: str
    simulator: str
    path_follower: str = "waypoint"
    smoothness: float = 0.0


@dataclass(frozen=True)
class Scenario:
    data: dict
    settings: RunSettings
    world_data: dict
    world: World
    actions_data: dict | None
    plan: Plan | None
    goal: str | None
    graph_path: Path
    graph: object | None
    graph_checksum: str
    events: tuple[ObstacleEvent, ...]
    max_ticks: int
    base_world_data: dict


def choice(value, label, choices):
    if value not in choices:
        raise InputError(f"{label}: expected one of {', '.join(choices)}")
    return value


def load_actions(actions_data: dict, world: World) -> Plan:
    fields(actions_data, "schema_version plan_id actions")
    version(actions_data)
    actions = []
    for entry in items(actions_data["actions"], "actions"):
        if isinstance(entry, dict) and entry.get("action_type") in ("GAZE", "PICK", "PLACE"):
            kind = entry["action_type"]
            fields(entry, "action_type robot_point target" + (" object_id" if kind != "GAZE" else ""),
                   "object_id" if kind == "GAZE" else "")
            object_id = identifier(entry["object_id"], "object ID") if "object_id" in entry else ""
            actions.append(Action(kind, object_id=object_id, robot_point=xyz(entry["robot_point"], "robot_point"),
                                  target=xyz(entry["target"], "target")))
            continue
        fields(entry, "action_type path")
        if entry["action_type"] != "FOLLOW":
            raise InputError("unknown scenario action type")
        points = []
        for point in items(entry["path"], "path"):
            fields(point, "x y")
            points.append((number(point["x"], "path x"), number(point["y"], "path y")))
        if not points:
            raise InputError("FOLLOW path is empty")
        actions.append(Action("FOLLOW", tuple(points)))
    if not actions:
        raise InputError("action sequence is empty")
    return Plan(identifier(actions_data["plan_id"], "plan_id"), world.robot.name, tuple(actions))


def load_events(data, world: World, max_ticks: int) -> tuple[ObstacleEvent, ...]:
    events = []
    active = set()
    for raw in items(data, "events"):
        if not isinstance(raw, dict) or "tick" not in raw or "type" not in raw:
            raise InputError("events require tick and type")
        tick = integer(raw["tick"], "event tick", 1)
        if tick > max_ticks or (events and tick < events[-1].tick):
            raise InputError("event ticks must be ordered and within the scenario duration")
        kind = raw["type"]
        if kind == "add_obstacle":
            fields(raw, "tick type obstacle_id center size", "expansion_m")
            name = identifier(raw["obstacle_id"], "obstacle ID")
            if name in active:
                raise InputError(f"obstacle {name} is already active")
            center = xyz(raw["center"], "obstacle center")
            size = xyz(raw["size"], "obstacle size")
            expansion = number(raw.get("expansion_m", world.robot.radius), "obstacle expansion_m")
            if min(size) <= 0 or expansion < 0:
                raise InputError("obstacle size must be positive and expansion_m must be non-negative")
            padding = expansion
            if any(not isfinite(abs(c) + s / 2 + extra)
                   for c, s, extra in zip(center, size, (padding, padding, 0.0))):
                raise InputError("expanded obstacle bounds must be finite")
            events.append(ObstacleEvent(tick, kind, name, Obstacle(center, size, expansion)))
            active.add(name)
        elif kind == "remove_obstacle":
            fields(raw, "tick type obstacle_id")
            name = identifier(raw["obstacle_id"], "obstacle ID")
            if name not in active:
                raise InputError(f"obstacle {name} is not active")
            events.append(ObstacleEvent(tick, kind, name))
            active.remove(name)
        else:
            raise InputError(f"unsupported world event type {kind!r}")
    return tuple(events)


def normalize_initial_state(state):
    fields(state, "robot_pose", "object_positions object_interaction_flags objects object_planning")
    fields(state["robot_pose"], "x y yaw")
    state = dict(state)
    if "objects" in state:
        if "object_positions" in state:
            raise InputError("initial_state: use either object_positions or objects")
        state["object_positions"] = state.pop("objects")
    if "object_planning" in state:
        if "object_interaction_flags" in state:
            raise InputError("initial_state: use either object_interaction_flags or object_planning")
        legacy = state.pop("object_planning")
        if not isinstance(legacy, dict):
            raise InputError("initial_state.object_planning: expected a mapping")
        state["object_interaction_flags"] = [
            {"type": "symbol", "match": name, "flags": flags} for name, flags in legacy.items()
        ]
    return state


def resolve_object_interaction_flags(data, graph):
    """Expand scenario rules into the per-symbol flags applied by Heracles."""
    setting = "initial_state.object_interaction_flags"
    rules = items(data, setting)
    if not rules:
        return {}
    objects = {}
    labels = set()
    if graph.has_layer("OBJECTS"):
        classes = graph.get_labelspace("OBJECTS").labels_to_names
        labels = set(classes.values())
        objects = {
            node.id.str(True).lower(): classes.get(getattr(node.attributes, "semantic_label", None))
            for node in graph.get_layer("OBJECTS").nodes
        }

    return resolve_interaction_rules(rules, objects, labels)


def resolve_interaction_rules(rules, objects, labels):
    setting = "initial_state.object_interaction_flags"
    by_label, by_symbol = {}, {}
    rules = items(rules, setting)
    for index, rule in enumerate(rules):
        context = f"{setting}[{index}]"
        fields(rule, "type match flags")
        kind = choice(rule["type"], f"{context}.type", ("symbol", "label"))
        match = rule["match"]
        if not isinstance(match, str) or not match.strip():
            raise InputError(f"{context}.match: expected a nonempty string")
        if kind == "symbol":
            if match not in objects:
                raise InputError(f"{context}: {match!r} is absent from the DSG OBJECTS layer")
            group = by_symbol
        else:
            if match not in labels:
                raise InputError(f"{context}: {match!r} is absent from the DSG OBJECTS label space")
            group = by_label
        if match in group:
            raise InputError(f"{context}: duplicate {kind} rule for {match!r}")
        flags = rule["flags"]
        fields(flags, "", "suspicious manipulable")
        for key, value in flags.items():
            if type(value) is not bool:
                raise InputError(f"{context}.flags.{key}: expected a boolean")
        group[match] = flags

    resolved = {}
    for symbol, label in objects.items():
        flags = {**by_label.get(label, {}), **by_symbol.get(symbol, {})}
        if flags:
            resolved[symbol] = flags
    return resolved


def read_run_settings(data, *, visualization=None, simulator=None, path_follower=None, smoothness=None):
    declared = RunSettings(
        choice(data.get("visualization", "rviz"), "visualization", VISUALIZATIONS),
        choice(data.get("simulator", "minimalist"), "simulator", SIMULATORS),
    )
    follower = choice(data.get("path_follower", "waypoint") if path_follower is None else path_follower,
                      "path_follower", PATH_FOLLOWERS)
    use_yaml_strength = smoothness is None and path_follower != "waypoint" and "smoothness" in data
    strength = data["smoothness"] if use_yaml_strength else smoothness
    if strength is not None or use_yaml_strength:
        strength = number(strength, "smoothness")
        if not 0 <= strength <= 1:
            raise InputError("smoothness must be between 0 and 1")
    if strength not in (None, 0) and follower == "waypoint":
        raise InputError("smoothness requires the spline path follower")
    return RunSettings(
        declared.visualization if visualization is None else choice(visualization, "visualization", VISUALIZATIONS),
        declared.simulator if simulator is None else choice(simulator, "simulator", SIMULATORS),
        follower, (0.5 if strength is None else strength) if follower != "waypoint" else 0.0,
    )


def world_generation_options(data):
    fields(data, "", "mode footprint_radius_m")
    return {
        "mode": choice(data.get("mode", "mesh_aware"), "world generator mode", GENERATOR_MODES),
        "footprint_radius_m": number(data["footprint_radius_m"], "footprint radius", 0)
        if "footprint_radius_m" in data else None,
    }


def load_scenario(path: Path, *, visualization=None, simulator=None, path_follower=None, smoothness=None, chat=False) -> Scenario:
    data = load_yaml(path)
    fields(data, "schema_version scenario_id max_duration_s dsg initial_state",
           "visualization simulator world generate_world seed actions pddl_goal events expected replanning manipulation_graph "
           "path_follower smoothness world_generation")
    version(data)
    initial_state = normalize_initial_state(data["initial_state"])
    data["initial_state"] = initial_state
    identifier(data["scenario_id"], "scenario_id")
    seed = integer(data.get("seed", 0), "seed", 0)
    duration = number(data["max_duration_s"], "max duration", 0)
    if not isfinite(duration / STEP):
        raise InputError("max_duration_s is too large")
    max_ticks = ceil(duration / STEP)

    def referenced(key):
        value = data[key]
        if not isinstance(value, str) or not value.strip():
            raise InputError(f"{key}: expected a file path")
        return (path.parent / value).resolve()

    if not chat and ("actions" in data) == ("pddl_goal" in data):
        raise InputError("specify exactly one of actions or pddl_goal")
    settings = read_run_settings(data, visualization=visualization, simulator=simulator,
                                 path_follower=path_follower, smoothness=smoothness)
    if chat:
        # An existing scenario can serve as the scene and initial-state template.
        for key in ("actions", "pddl_goal", "expected", "replanning", "manipulation_graph"):
            data.pop(key, None)
    planning = chat or "pddl_goal" in data
    goal = data.get("pddl_goal")
    if "object_interaction_flags" in initial_state and not planning:
        raise InputError("initial_state.object_interaction_flags requires a PDDL scenario or chat session")
    if "manipulation_graph" in data:
        if not planning:
            raise InputError("manipulation_graph requires a PDDL scenario")
        choice(data["manipulation_graph"], "manipulation_graph", ("unchanged", "write_back"))
    if "replanning" in data and (not planning or type(data["replanning"]) is not bool):
        raise InputError("replanning: expected a boolean in a PDDL scenario")
    if "pddl_goal" in data and (
        not isinstance(goal, str) or not goal.strip().startswith("(") or not goal.strip().endswith(")")
    ):
        raise InputError("pddl_goal: expected a parenthesized PDDL expression")
    if ("world" in data) == ("generate_world" in data):
        raise InputError("specify exactly one of world or generate_world")
    from .graph_io import apply_world_navigation, load_snapshot, read_snapshot_json, validate_navigation_source

    graph_path = referenced("dsg")
    if "world" in data:
        if "world_generation" in data:
            raise InputError("world_generation requires generate_world: true")
        base_world_data = load_yaml(referenced("world"))
        if not planning:
            checksum = read_snapshot_json(graph_path)[1]
    else:
        if data["generate_world"] is not True:
            raise InputError("generate_world must be true")
        from .world_generation import generate

        generation = world_generation_options(data.get("world_generation", {}))
        base_world_data, checksum = generate(graph_path, **generation)

    world_data = apply_initial_state(base_world_data, initial_state)
    world = load_world(world_data)
    graph = None
    if planning:
        if world.robot.name != "hilbert":
            raise InputError("the bundled planner configuration requires robot hilbert")
        try:
            graph, graph_checksum = load_snapshot(graph_path)
        except ModuleNotFoundError as error:
            raise InputError("Planning requires the installed Spark-DSG bindings") from error
        if "generate_world" in data and graph_checksum != checksum:
            raise InputError("DSG changed between world generation and planner loading")
        checksum = graph_checksum
        apply_world_navigation(graph, world_data, checksum)
        if "object_interaction_flags" in initial_state:
            resolve_object_interaction_flags(initial_state["object_interaction_flags"], graph)
    else:
        validate_navigation_source(world_data, checksum)

    actions_data = load_yaml(referenced("actions")) if "actions" in data else None
    plan = load_actions(actions_data, world) if actions_data is not None else None
    events = load_events(data.get("events", []), world, max_ticks)
    if "expected" in data:
        expected = data["expected"]
        fields(expected, "terminal_status reason")
        if expected["terminal_status"] not in ("SUCCESS", "FAILED") or not isinstance(expected["reason"], str):
            raise InputError("expected must give SUCCESS or FAILED and a reason string")
    resolved = {
        **data, "seed": seed, "visualization": settings.visualization, "simulator": settings.simulator,
        "dsg": str(graph_path),
    }
    if settings.simulator == "physics" or settings.path_follower != "waypoint" or "path_follower" in data:
        resolved.update(path_follower=settings.path_follower, smoothness=settings.smoothness)
    for key in ("world", "actions"):
        if key in data:
            resolved[key] = str(referenced(key))
    return Scenario(resolved, settings, world_data, world, actions_data, plan, goal,
                    graph_path, graph, checksum, events, max_ticks, base_world_data)


def apply_initial_state(world_data, state):
    resolved = deepcopy(world_data)
    fields(resolved, "schema_version world_id frame_id robot navigation", "objects")
    if not isinstance(resolved["robot"], dict):
        raise InputError("world robot must be a mapping")
    resolved["robot"]["initial_pose"] = state["robot_pose"]
    if "object_positions" in state:
        objects = resolved.get("objects", {})
        if not isinstance(state["object_positions"], dict):
            raise InputError("initial_state.object_positions must be a mapping")
        if not isinstance(objects, dict):
            raise InputError("world objects must be a mapping")
        resolved["objects"] = {**objects, **state["object_positions"]}
    return resolved
