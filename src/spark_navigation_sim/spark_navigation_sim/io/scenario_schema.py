"""Load versioned scenarios and reject unknown or ambiguous input."""

import re
from dataclasses import dataclass
from math import ceil, dist, isfinite
from pathlib import Path

import yaml

from ..domain.motion import STEP, Action, Plan
from ..domain.world import EPSILON, Event, Robot, World, edge_key, interior_crossing, on_segment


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


def load_world(data: dict) -> World:
    fields(data, "schema_version world_id frame_id robot navigation")
    version(data)
    identifier(data["world_id"], "world_id")
    config = data["robot"]
    fields(config, "name initial_pose max_linear_speed_mps max_angular_speed_radps goal_tolerance_m footprint_radius_m")
    pose = config["initial_pose"]
    fields(pose, "x y yaw")
    robot = Robot(
        identifier(config["name"], "robot name"),
        (number(pose["x"], "initial x"), number(pose["y"], "initial y")),
        number(pose["yaw"], "initial yaw"),
        number(config["max_linear_speed_mps"], "linear speed", 0),
        number(config["max_angular_speed_radps"], "angular speed", 0),
        number(config["goal_tolerance_m"], "goal tolerance", 0),
        number(config["footprint_radius_m"], "footprint radius", 0),
    )
    if data["frame_id"] != f"{robot.name}/map":
        raise InputError("world frame_id must be <robot>/map")
    if "-" in robot.name:
        raise InputError("robot name must be a valid ROS namespace token")
    nav = data["navigation"]
    fields(nav, "source waypoints edges certified_clearance_radius_m")
    if nav["source"] != "explicit_route_graph":
        raise InputError("navigation.source must be explicit_route_graph")
    if number(nav["certified_clearance_radius_m"], "clearance radius", 0) < robot.radius:
        raise InputError("route graph clearance is smaller than the robot footprint")
    waypoints = {}
    if not isinstance(nav["waypoints"], dict):
        raise InputError("waypoints must be a mapping")
    for name, point in nav["waypoints"].items():
        identifier(name, "waypoint")
        fields(point, "x y", "dsg_node")
        xy = number(point["x"], f"{name}.x"), number(point["y"], f"{name}.y")
        if any(dist(xy, other) <= EPSILON for other in waypoints.values()):
            raise InputError(f"{name}: coincident waypoints")
        waypoints[name] = xy
    edges = []
    for raw in items(nav["edges"], "edges"):
        edge = read_edge(raw, waypoints)
        if edge in edges:
            raise InputError(f"duplicate edge {edge}")
        a, b = edge
        if any(on_segment(point, waypoints[a], waypoints[b])
               for name, point in waypoints.items() if name not in edge):
            raise InputError(f"{edge}: split edge at intermediate waypoints")
        for c, d in edges:
            if interior_crossing(waypoints[a], waypoints[b], waypoints[c], waypoints[d]):
                raise InputError(f"{edge} crosses {(c, d)}. Declare the junction as a waypoint")
        edges.append(edge)
    world = World(data["frame_id"], robot, waypoints, tuple(edges))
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
class Scenario:
    data: dict
    world_data: dict
    actions_data: dict
    world: World
    plan: Plan
    events: tuple[Event, ...]
    max_ticks: int


def load_scenario(path: Path) -> Scenario:
    data = load_yaml(path)
    fields(data, "schema_version scenario_id mode world seed actions max_duration_s events expected")
    version(data)
    identifier(data["scenario_id"], "scenario_id")
    if data["mode"] != "executor_only":
        raise InputError("mode must be executor_only")
    integer(data["seed"], "seed", 0)
    duration = number(data["max_duration_s"], "max duration", 0)
    max_ticks = ceil(duration / STEP)

    def referenced(key):
        value = data[key]
        if not isinstance(value, str) or not value:
            raise InputError(f"{key}: expected a file path")
        return load_yaml(path.parent / value)

    world_data = referenced("world")
    world = load_world(world_data)
    actions_data = referenced("actions")
    fields(actions_data, "schema_version plan_id actions")
    version(actions_data)
    actions = []
    for entry in items(actions_data["actions"], "actions"):
        fields(entry, "action_type path")
        if entry["action_type"] != "FOLLOW":
            raise InputError("scenario paths must use FOLLOW")
        points = []
        for point in items(entry["path"], "path"):
            fields(point, "x y")
            points.append((number(point["x"], "path x"), number(point["y"], "path y")))
        if not points:
            raise InputError("FOLLOW path is empty")
        actions.append(Action("FOLLOW", tuple(points)))
    if not actions:
        raise InputError("action sequence is empty")
    plan = Plan(identifier(actions_data["plan_id"], "plan_id"), world.robot.name, tuple(actions))
    events = []
    for raw in items(data["events"], "events"):
        fields(raw, "tick type edge")
        tick = integer(raw["tick"], "event tick", 1)
        edge = read_edge(raw["edge"], world.waypoints)
        if edge not in world.edges or raw["type"] not in ("block_edge", "unblock_edge"):
            raise InputError(f"unsupported world event {raw}")
        if tick > max_ticks or (events and tick < events[-1].tick):
            raise InputError("event ticks must be ordered and within the scenario duration")
        events.append(Event(tick, raw["type"], edge))
    expected = data["expected"]
    fields(expected, "terminal_status reason")
    if expected["terminal_status"] not in ("SUCCESS", "FAILED") or not isinstance(expected["reason"], str):
        raise InputError("expected must give SUCCESS or FAILED and a reason string")
    return Scenario(data, world_data, actions_data, world, plan, tuple(events), max_ticks)
