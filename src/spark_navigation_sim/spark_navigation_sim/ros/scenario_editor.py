"""Launch the RViz scenario editor against a saved graph or scenario."""

import argparse
import json
import os
import signal
import subprocess
import sys
from copy import copy, deepcopy
from dataclasses import asdict, replace
from math import atan2, ceil, cos, dist, sin
from pathlib import Path
from tempfile import TemporaryDirectory, mkdtemp
from uuid import uuid4

import rclpy
import spark_dsg
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, TransformStamped
from interactive_markers import InteractiveMarkerServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback
from visualization_msgs.msg import Marker, MarkerArray

from ..adapters.dcist_messages import read_plan
from ..domain.motion import STEP
from ..domain.world import OBSTACLE_VERTICAL_CLEARANCE_M, box_segments
from ..io.diagnostics import export_diagnostics, show_log_tails
from ..io.graph_io import apply_object_positions, apply_world_navigation, load_snapshot
from ..io.scenario_draft import PREDICATES, ScenarioDraft, parse_clauses, read_expression, xyz_dict
from ..io.scenario_schema import (
    GENERATOR_MODES, MESH_NAVIGATION, InputError, choice, identifier, integer, load_events, load_scenario,
    number, read_run_settings,
)
from ..io.world_generation import OUTPUT_ROOT
from .graph_publisher_node import SnapshotPublisher
from .marker_palette import BLOCKED_EDGE, OBSTACLE_BOX, OPEN_EDGE, ROBOT_FOOTPRINT
from .processes import stop
from .visualization import DEFAULT_HYDRA_CONFIG, display, marker, point, start_scene_visualizer

FRAME = "scenario_map"
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SCENARIOS = OUTPUT_ROOT / "scenarios"


class ScenarioEditor(Node):
    def __init__(self, draft, directory, planner_check):
        super().__init__("editor", namespace=f"/scenario_editor_{uuid4().hex[:10]}")
        self.directory = directory
        self.planner_check = planner_check
        self.probe = None
        self.plan_preview = None
        self.preview_tick = 0
        self.active_tab = "start"
        self.mode = None
        self.selection = None
        self.object_point = None
        self.obstacle_center = None
        self.event_candidate = None
        self.generation = 0
        self.scene_processes = []
        self.scene_subscriptions = []
        self.state = self.create_publisher(String, "state", LATCHED)
        self.markers = self.create_publisher(MarkerArray, "draft", LATCHED)
        self.graph_topic = f"{self.get_namespace()}/scene_graph"
        self.snapshots = SnapshotPublisher(self, self.graph_topic, FRAME)
        self.create_timer(1.0, self.publish_scene)
        self.create_subscription(String, "command", self.on_command, 10)
        self.create_subscription(PointStamped, "pick", self.on_pick, 10)
        self.create_subscription(PoseWithCovarianceStamped, "start_pose", self.on_pose, 10)
        self.create_timer(0.25, self.poll_probe)
        self.static_tf = StaticTransformBroadcaster(self)
        origin = TransformStamped()
        origin.header.frame_id = FRAME
        origin.header.stamp = self.get_clock().now().to_msg()
        origin.child_frame_id = f"{self.get_namespace().lstrip('/')}_origin"
        origin.transform.rotation.w = 1.0
        self.static_tf.sendTransform(origin)
        self.handles = InteractiveMarkerServer(self, f"{self.get_namespace()}/handles")
        self.open_scene(draft)

    def open_scene(self, draft):
        graph, checksum = load_snapshot(draft.graph_path)
        if checksum != draft.checksum:
            raise InputError("Scene graph changed while opening the scenario")
        source = graph.to_binary(False)
        payload = self.scene_payload(draft, source)
        directory = Path(mkdtemp(prefix="scene_", dir=self.directory))
        processes = []
        previous = set(self.subscriptions)
        try:
            start_scene_visualizer(DEFAULT_HYDRA_CONFIG, draft.graph_path, graph, FRAME,
                                   self.get_namespace(), directory, self, processes, LATCHED,
                                   graph_topic=self.graph_topic)
        except Exception:
            for process in processes:
                stop(process)
            for subscription in set(self.subscriptions) - previous:
                self.destroy_subscription(subscription)
            raise
        self.close_scene()
        self.scene_subscriptions = list(set(self.subscriptions) - previous)
        self.scene_processes = processes
        self.generation += 1
        self.source_graph = source
        self.payload = payload
        self.draft = draft
        self.preview_tick = 0
        self.mode = self.selection = self.obstacle_center = self.object_point = None
        self.plan_preview = None
        self.clear_candidate()
        self.publish_scene()

    def scene_payload(self, draft, source):
        graph = spark_dsg.DynamicSceneGraph.from_binary(source)
        if draft.chat or "pddl_goal" in draft.data or draft.world_data["navigation"]["source"] == MESH_NAVIGATION:
            apply_world_navigation(graph, draft.world_data, draft.checksum)
        overrides = draft.data["initial_state"].get("object_positions", {})
        if "actions" in draft.data:
            overrides = {name: position for name, position in overrides.items() if name in draft.object_sources}
        apply_object_positions(graph, overrides)
        return graph.to_binary(False)

    def publish_scene(self):
        self.snapshots.publish(self.payload)

    def update_scene(self, draft):
        payload = self.scene_payload(draft, self.source_graph)
        self.draft, self.payload = draft, payload
        self.publish_scene()

    def clear_candidate(self):
        self.event_candidate = None
        self.handles.erase("obstacle_center")
        self.handles.applyChanges()

    def candidate_events(self, index, event):
        events = list(self.draft.data.get("events", []))
        if index == -1:
            events.append(event)
        else:
            events[index] = event
        return self.draft.ordered_events(events)

    def show_handle(self, center):
        handle = InteractiveMarker(name="obstacle_center", description="Move obstacle center", scale=0.6)
        handle.header.frame_id = FRAME
        handle.pose.position = point((center["x"], center["y"], center["z"]))
        handle.pose.orientation.w = 1.0
        for name, rotation_axis, sign in (("x", None, 1), ("y", "z", 1), ("z", "y", -1)):
            control = InteractiveMarkerControl(name=f"move_{name}", interaction_mode=InteractiveMarkerControl.MOVE_AXIS)
            control.orientation.w = 1.0 if rotation_axis is None else 2**-0.5
            if rotation_axis is not None:
                setattr(control.orientation, rotation_axis, sign * 2**-0.5)
            handle.controls.append(control)
        self.handles.insert(handle, feedback_callback=self.on_drag, feedback_type=InteractiveMarkerFeedback.POSE_UPDATE)
        self.handles.applyChanges()

    def on_drag(self, feedback):
        if self.event_candidate is None:
            return
        index, event = self.event_candidate
        p = feedback.pose.position
        changed = {**event, "center": xyz_dict((p.x, p.y, p.z))}
        try:
            self.candidate_events(index, changed)
        except InputError as error:
            self.publish(str(error), redraw=False)
            return
        self.event_candidate = index, changed
        self.publish("Obstacle center moved. Apply Event to keep the changes.")

    def close_scene(self):
        for subscription in self.scene_subscriptions:
            self.destroy_subscription(subscription)
        for process in self.scene_processes:
            stop(process)
        self.scene_processes.clear()
        self.scene_subscriptions.clear()

    def goal_markers(self, start):
        draft = self.draft
        goals = draft.clauses
        labels = {}
        for clause in goals or ():
            term = read_expression(clause)
            predicate, *args = term[1] if term[0] == "not" else term
            caption = f"{predicate}({','.join(args)})"
            if term[0] == "not":
                caption = f"not({caption})"
            targets = [draft.symbols[kind][name] for kind, name in zip(PREDICATES[predicate], args)
                       if name in draft.symbols[kind]]
            for position in dict.fromkeys(tuple(target) for target in (targets or [start])):
                labels.setdefault(position, []).append(caption)
        if goals is None and draft.data.get("pddl_goal"):
            labels[start] = [draft.data["pddl_goal"]]
        for index, ((x, y, z), clauses) in enumerate(labels.items()):
            dot = marker(FRAME, "saved_goals", 2 * index, Marker.SPHERE, (0.68, 0.62, 0.94, 0.9))
            dot.pose.position = point((x, y, z + 0.05))
            dot.scale.x = dot.scale.y = dot.scale.z = 0.16
            yield dot
            label = marker(FRAME, "saved_goals", 2 * index + 1, Marker.TEXT_VIEW_FACING, (0.85, 0.8, 1.0, 1.0))
            label.pose.position = point((x, y, z + 0.48 + 0.08 * (len(clauses) - 1)))
            label.scale.z, label.text = 0.16, "\n".join(clauses)
            yield label

    def publish(self, status="", *, redraw=True):
        draft = self.draft
        pose = draft.data["initial_state"]["robot_pose"]
        x, y, yaw = (pose[name] for name in ("x", "y", "yaw"))
        z = draft.world.elevation((x, y))
        temporary = self.candidate_events(*self.event_candidate) if self.event_candidate is not None else None
        world = draft.preview(self.preview_tick, temporary)
        flags = draft.object_flags()
        preview = self.plan_preview if self.plan_preview and self.plan_preview[0] == draft.data else None
        if redraw:
            markers = [Marker(action=Marker.DELETEALL)]
            markers[0].header.frame_id = FRAME
            for blocked, edges, color in ((False, set(world.edges) - world.blocked, OPEN_EDGE),
                                          (True, world.blocked, BLOCKED_EDGE)):
                route = marker(FRAME, "routes", int(blocked), Marker.LINE_LIST, color)
                route.scale.x = 0.04 if blocked else 0.02
                route.points = [point((*world.waypoints[name], world.elevations.get(name, 0.0)))
                                for edge in sorted(edges) for name in edge]
                markers.append(route)
            start_color = ROBOT_FOOTPRINT if self.active_tab == "start" else (*ROBOT_FOOTPRINT[:3], 0.65)
            start = marker(FRAME, "start", 0, Marker.ARROW, start_color)
            start.scale.x, start.scale.y, start.scale.z = 0.65, 0.13, 0.13
            start.pose.position = point((x, y, z + 0.08))
            start.pose.orientation.z, start.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
            markers.append(start)
            markers.extend(self.goal_markers((x, y, z)))
            if preview:
                markers.extend(self.plan_markers(preview[1]))
            if self.active_tab in ("goals", "objects") and self.selection is not None:
                kind, name = self.selection
                selected = marker(FRAME, "selection", 0, Marker.SPHERE, (0.98, 0.76, 0.35, 1.0))
                selected.pose.position = point(draft.symbols[kind][name])
                selected.scale.x = selected.scale.y = selected.scale.z = 0.22
                markers.append(selected)
                label = marker(FRAME, "selection", 1, Marker.TEXT_VIEW_FACING, (1.0, 0.92, 0.7, 1.0))
                sx, sy, sz = draft.symbols[kind][name]
                label.pose.position = point((sx, sy + 0.18, sz + 0.25))
                category = draft.object_classes.get(name) if kind == "object" else None
                label.scale.z, label.text = 0.22, f"{category} [{name}]" if category else name
                markers.append(label)
                if kind == "object":
                    for obj, center, size in draft.boxes:
                        if obj == name:
                            box = marker(FRAME, "selection", 2, Marker.LINE_LIST, (0.98, 0.76, 0.35, 1.0))
                            box.scale.x = 0.03
                            box.points = [point(xyz) for xyz in box_segments(center, size)]
                            markers.append(box)
                            break
            if self.active_tab == "objects" and self.object_point is not None:
                cursor = marker(FRAME, "object_position", 0, Marker.SPHERE, (0.25, 0.86, 0.95, 1.0))
                cursor.pose.position = point(self.object_point)
                cursor.scale.x = cursor.scale.y = cursor.scale.z = 0.16
                markers.append(cursor)
            if self.active_tab == "events" and self.obstacle_center is not None:
                cursor = marker(FRAME, "obstacle_center", 0, Marker.SPHERE, OBSTACLE_BOX)
                cursor.pose.position = point(self.obstacle_center)
                cursor.scale.x = cursor.scale.y = cursor.scale.z = 0.16
                markers.append(cursor)
            saved_events = load_events(draft.data.get("events", []), draft.world,
                                       ceil(draft.data["max_duration_s"] / STEP))
            boxes = [(event.obstacle, False) for index, event in enumerate(saved_events)
                     if event.obstacle is not None and (self.event_candidate is None or
                                                         index != self.event_candidate[0])]
            if self.event_candidate is not None:
                candidate = self.event_candidate[1]
                event, = load_events([candidate], draft.world, ceil(draft.data["max_duration_s"] / STEP))
                boxes.append((event.obstacle, True))
            for index, (obstacle, editing) in enumerate(boxes):
                padding = obstacle.expansion_m
                sx, sy, sz = obstacle.size
                color = OBSTACLE_BOX if editing else (0.92, 0.59, 0.33, 0.65)
                for expanded, size, color in (
                    (0, obstacle.size, color),
                    (1, (sx + 2 * padding, sy + 2 * padding, sz + 2 * OBSTACLE_VERTICAL_CLEARANCE_M),
                     (0.95, 0.8, 0.58, 0.45)),
                ):
                    if expanded and not editing:
                        continue
                    box = marker(FRAME, "obstacles", 2 * index + expanded, Marker.LINE_LIST, color)
                    box.scale.x = 0.035 if not expanded else 0.018
                    box.points = [point(xyz) for xyz in box_segments(obstacle.center, size)]
                    markers.append(box)
            self.markers.publish(MarkerArray(markers=markers))
        goal = draft.data.get("pddl_goal", "")
        warnings = [draft.pose_warning((x, y, z)), *draft.goal_warnings(flags)]
        if draft.clauses:
            try:
                draft.validate_goal(draft.clauses)
            except InputError as error:
                warnings.append(str(error))
        self.state.publish(String(data=json.dumps({
            "generation": self.generation, "graph": str(draft.graph_path),
            "source": str(draft.source or ""), "name": draft.data["scenario_id"],
            "pose": pose, "elevation": z, "duration": draft.data["max_duration_s"], "can_replan": bool(goal),
            "replanning": draft.data.get("replanning", False),
            "simulator": draft.data.get("simulator", "minimalist"),
            "path_follower": draft.data.get("path_follower", "waypoint"),
            "smoothness": draft.data.get("smoothness"),
            "manipulation_graph": draft.data.get("manipulation_graph", "unchanged"),
            "chat": draft.chat,
            "planner_check": self.planner_check and bool(goal) and self.probe is None,
            "editable_goal": draft.clauses is not None, "goal": goal,
            "scripted": draft.data.get("actions", ""),
            "clauses": draft.clauses, "events": draft.data.get("events", []),
            "symbols": {kind: sorted(symbols) for kind, symbols in draft.symbols.items()},
            "objects": {name: {"label": draft.object_classes.get(name), "position": xyz_dict(position),
                               **flags.get(name, {})}
                        for name, position in draft.objects.items()},
            "labels": draft.class_names, "interaction_rules": draft.interaction_rules,
            "inspectable": sorted(name for name, values in flags.items() if values["suspicious"]),
            "object_point": self.object_point,
            "world_path": draft.data.get("world", ""),
            "world_generation": draft.data.get("world_generation", {}),
            "world_info": {"source": draft.world_data["navigation"]["source"], "radius": world.robot.radius,
                           "waypoints": len(world.waypoints), "edges": len(world.edges)},
            "plan_actions": [f"{i}. {item['kind']} {item['object_id']}".rstrip()
                             for i, item in enumerate(preview[1], 1)] if preview else [],
            "selection": self.selection, "obstacle_center": self.obstacle_center,
            "event_center": self.event_candidate[1]["center"] if self.event_candidate else None,
            "preview_tick": self.preview_tick, "blocked": len(world.blocked),
            "default_clearance": world.robot.radius,
            "can_overwrite": draft.source is not None and draft.source.parent == SCENARIOS.resolve(),
            "warning": "\n".join(filter(None, warnings)), "status": status,
        })))

    def plan_markers(self, actions):
        for index, action in enumerate(actions):
            if action["kind"] == "FOLLOW":
                line = marker(FRAME, "planner_route", index, Marker.LINE_STRIP, (0.25, 0.86, 0.95, 1.0))
                line.scale.x = 0.075
                line.points = [point((*xy, self.draft.world.elevation(xy) + 0.10)) for xy in action["points"]]
                yield line
            elif action["kind"] == "GAZE" and action["robot_point"] and action["target"]:
                line = marker(FRAME, "planner_inspection", index, Marker.LINE_LIST, (1.0, 0.72, 0.19, 1.0))
                line.scale.x = 0.055
                line.points = [point(action["robot_point"]), point(action["target"])]
                yield line
                label = marker(FRAME, "planner_inspection_label", index, Marker.TEXT_VIEW_FACING,
                               (1.0, 0.85, 0.50, 1.0))
                x, y, z = action["target"]
                label.pose.position = point((x, y, z + 0.3))
                label.scale.z = 0.2
                label.text = f"Inspect {action['object_id']}"
                yield label

    def on_pose(self, message):
        if message.header.frame_id != FRAME or self.active_tab != "start":
            return
        pose = message.pose.pose
        q = pose.orientation
        try:
            yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            warning = self.draft.set_pose(pose.position.x, pose.position.y, yaw, snap=True)
            self.publish(warning or "Set start pose from viewport")
        except InputError as error:
            self.publish(str(error), redraw=False)

    def on_pick(self, message):
        if message.header.frame_id != FRAME or self.mode is None:
            return
        p = (message.point.x, message.point.y, message.point.z)
        if self.mode == "object_position":
            self.object_point = p
            self.mode = None
            self.publish("Object position picked. Apply Position to keep it.")
            return
        if self.mode == "obstacle":
            self.clear_candidate()
            self.obstacle_center = p
            self.publish("Obstacle XY and floor selected. Adjust its center and size in Events.")
            return
        if self.mode == "start":
            distance, position = min((dist(p, position), position) for position in self.draft.waypoints.values())
            if distance > 1.0:
                self.publish("No nearby start waypoint. Pick on a traversable surface.", redraw=False)
                return
            yaw = self.draft.data["initial_state"]["robot_pose"]["yaw"]
            self.draft.set_pose(*position[:2], yaw)
            self.publish("Start pose selected by waypoint")
            return
        kind = "object" if self.mode == "inspection" else self.mode
        symbols = self.draft.symbols[kind]
        if self.mode == "inspection":
            flags = self.draft.object_flags()
            symbols = {name: position for name, position in symbols.items()
                       if flags[name]["suspicious"]}
        direct_hit = False
        if kind == "object":
            hits = {name: symbols[name] for name, center, size in self.draft.boxes
                    if name in symbols and all(abs(value - middle) <= extent / 2 + 0.05
                           for value, middle, extent in zip(p, center, size))}
            if hits:
                symbols = hits
                direct_hit = True
        ranked = sorted((dist(p, position), name) for name, position in symbols.items())
        if not ranked or (self.mode != "region" and not direct_hit and ranked[0][0] > 1.0):
            self.publish(f"No nearby {self.mode} target. Try clicking a marker or selecting its ID in the panel.",
                         redraw=False)
            return
        self.selection = (kind, ranked[0][1])
        self.object_point = None
        self.publish(f"Selected {ranked[0][1]}")

    def on_command(self, message):
        try:
            status = self.command(json.loads(message.data))
            self.publish(status)
        except (OSError, ValueError, KeyError, IndexError, TypeError, RuntimeError) as error:
            self.publish(str(error), redraw=False)

    def command(self, request):
        draft = self.draft
        action = request["action"]
        if action == "open":
            self.open_scene(ScenarioDraft(scenario=Path(request["path"])))
            return "Scenario opened"
        if action == "refresh":
            return "Scene ready"
        if action == "active_tab":
            self.active_tab = request["tab"]
            self.mode = self.selection = self.obstacle_center = self.object_point = None
            if self.active_tab != "events":
                self.clear_candidate()
            return ""
        if action in ("reset", "new"):
            if action == "new":
                self.open_scene(ScenarioDraft(dsg=draft.graph_path, chat=draft.chat,
                                               world_generation=draft.data.get("world_generation")))
                return "New draft"
            candidate = copy(draft)
            candidate.reset()
            self.update_scene(candidate)
            self.clear_candidate()
            self.preview_tick = 0
            self.mode = self.selection = self.obstacle_center = self.object_point = None
            return "Restored the last saved draft"
        if action == "mode":
            if request["mode"] not in (*draft.symbols, "obstacle", "start", "inspection", "object_position"):
                raise InputError("Unknown viewport selection mode")
            if request["mode"] == "object_position":
                name = request.get("name")
                if name not in draft.objects:
                    raise InputError("Select an object before picking its starting position")
                self.selection = ("object", name)
                self.object_point = None
            self.mode = request["mode"]
            if self.mode == "object_position":
                return "Use Publish Point in RViz to pick the object's starting position"
            return f"Use Publish Point in the RViz toolbar to pick a {self.mode}"
        if action == "select":
            kind, name = request["kind"], request["name"]
            if name not in draft.symbols[kind]:
                raise InputError(f"Unknown {kind} {name}")
            self.selection = kind, name
            self.object_point = None
            return f"Selected {name}"
        if action == "pose":
            return draft.set_pose(request["x"], request["y"], request["yaw"], snap=request["snap"]) or "Start pose set"
        if action == "object_position":
            candidate = copy(draft)
            candidate.data = deepcopy(draft.data)
            candidate.set_object_position(request["name"], request["position"])
            self.update_scene(candidate)
            if request["name"] not in candidate.objects:
                self.selection = None
            self.object_point = None
            return "Object position updated"
        if action == "interaction_rule":
            draft.set_interaction_rule(request["type"], request["match"], request["flags"])
            return "Object interaction rule updated"
        if action == "world":
            candidate = copy(draft)
            candidate.data = deepcopy(draft.data)
            source = choice(request["source"], "world source", ("file", *GENERATOR_MODES))
            if source == "file":
                if not isinstance(request.get("path"), str) or not request["path"].strip():
                    raise InputError("Choose a world YAML file")
                snapped = candidate.set_world(path=request["path"])
            else:
                options = {"mode": source}
                if request.get("radius") is not None:
                    options["footprint_radius_m"] = request["radius"]
                snapped = candidate.set_world(generation=options)
            candidate.ordered_events(candidate.data.get("events", []))
            self.update_scene(candidate)
            self.clear_candidate()
            self.preview_tick = 0
            self.mode = self.selection = self.obstacle_center = self.object_point = None
            return "World applied. Start snapped to the nearest waypoint." if snapped else "World applied"
        if action == "settings" or (action in ("save", "check") and "settings" in request):
            settings = request if action == "settings" else request["settings"]
            name = identifier(settings["name"], "scenario name")
            duration = number(settings["duration"], "duration", 0)
            if not duration < STEP * 10**9:
                raise InputError("Duration is too large")
            load_events(draft.data.get("events", []), draft.world, ceil(duration / STEP))
            updated = {**draft.data, "scenario_id": name, "max_duration_s": duration,
                       "simulator": settings["simulator"], "path_follower": settings["path_follower"]}
            if settings.get("smoothness") is None:
                updated.pop("smoothness", None)
            else:
                updated["smoothness"] = settings["smoothness"]
            read_run_settings(updated)
            if "pddl_goal" in updated:
                updated["replanning"] = bool(settings["replanning"])
                updated["manipulation_graph"] = choice(
                    settings["manipulation_graph"], "manipulation write-back", ("unchanged", "write_back")
                )
            draft.data = updated
            self.clear_candidate()
            if action == "settings":
                return "Scenario settings updated"
        if action in ("add_clause", "remove_clause"):
            clauses = draft.clauses
            if clauses is None:
                raise InputError("This goal is read-only in the clause editor")
            if action == "add_clause":
                parsed = parse_clauses(request["clause"])
                if parsed is None or len(parsed) != 1:
                    raise InputError("Choose a predicate with the required targets")
                clause = parsed[0]
                if clause.startswith("(suspicious "):
                    raise InputError("Use Inspect flagged object to clear suspicion")
                if clause.startswith("(not (suspicious "):
                    obj = clause.split()[2].rstrip(")")
                    if not draft.object_flags().get(obj, {}).get("suspicious", False):
                        raise InputError(f"{obj} starts unflagged. This planner cannot require its inspection.")
                if clause in clauses:
                    raise InputError("That goal clause is already present")
                clauses.append(clause)
                draft.validate_goal(clauses)
            else:
                clauses.pop(integer(request["index"], "clause index", 0))
            draft.set_clauses(clauses)
            self.selection = None
            return "Goal updated"
        if action == "clear_candidate":
            self.clear_candidate()
            self.obstacle_center = None
            if "index" in request:
                index = integer(request["index"], "event index", 0)
                self.preview_tick = draft.data["events"][index]["tick"]
            return "Showing saved events"
        if action == "preview_event":
            if self.active_tab != "events":
                return ""
            event = request["event"]
            index = integer(request["index"], "event index", -1)
            if event["type"] != "add_obstacle":
                raise InputError("Only add-obstacle events have a box to preview")
            self.candidate_events(index, event)
            previous = self.event_candidate
            self.event_candidate = index, event
            self.obstacle_center = None
            self.preview_tick = event["tick"]
            if previous is None or previous[1]["center"] != event["center"]:
                self.show_handle(event["center"])
            return "Use Interact in the RViz toolbar to drag the center. Apply Event to keep the changes."
        if action in ("set_event", "remove_event"):
            events = list(draft.data.get("events", []))
            index = integer(request["index"], "event index", -1)
            if action == "remove_event":
                if index < 0:
                    raise InputError("Select an event to delete")
                events.pop(index)
            elif index == -1:
                events.append(request["event"])
            else:
                events[index] = request["event"]
            draft.set_events(events)
            self.clear_candidate()
            if action == "set_event":
                self.preview_tick = request["event"]["tick"]
                self.obstacle_center = None
            return "Events updated"
        if action == "save":
            path = draft.export(SCENARIOS.resolve(), overwrite=request["overwrite"])
            print(f"Saved {path}", flush=True)
            return f"Saved {path}"
        if action == "check":
            if not self.planner_check or self.probe is not None or "pddl_goal" not in draft.data:
                raise InputError("Open the Scenario Editor with EDITOR_CHECK=1 to enable planner checks")
            draft.validate()
            check_dir = Path(mkdtemp(prefix="check_", dir=self.directory))
            path = check_dir / "draft.yaml"
            path.write_text(yaml.safe_dump(draft.data), encoding="utf-8")
            self.probe_snapshot = path.read_text(encoding="utf-8")
            self.probe_input = deepcopy(draft.data)
            self.plan_preview = None
            with (check_dir / "check.log").open("w") as log:
                self.probe = subprocess.Popen(
                    [sys.executable, "-m", "spark_navigation_sim.ros.scenario_editor", "--probe", str(path)],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self.probe_dir = check_dir
            return "Checking the current draft with OmniPlanner"
        raise InputError(f"Unknown Scenario Editor command {action}")

    def poll_probe(self):
        if self.probe is None or self.probe.poll() is None:
            return
        self.probe = None
        result = self.probe_dir / "result.txt"
        if result.exists():
            message = result.read_text().strip()
            actions = self.probe_dir / "actions.json"
            if actions.exists():
                self.plan_preview = (self.probe_input, json.loads(actions.read_text(encoding="utf-8")))
        else:
            show_log_tails(self.probe_dir)
            message = "Planner check failed. See the terminal for details."
        if self.probe_snapshot != yaml.safe_dump(self.draft.data):
            message += " (earlier draft)"
        self.publish(message)


def rviz_config(node):
    path = node.directory / "scenario_editor.rviz"
    default = Path(get_package_share_directory("rviz_common")) / "default.rviz"
    config = yaml.safe_load(default.read_text())
    config["Window Geometry"]["Hide Left Dock"] = True
    config["Panels"].append({"Class": "spark_rviz_ready/ScenarioEditorPanel", "Name": "Scenario Editor"})
    namespace = node.get_namespace()
    manager = config["Visualization Manager"]
    manager["Global Options"]["Fixed Frame"] = FRAME
    manager["Displays"] = [
        {**display("Scene mesh", "Marker", f"{namespace}/hydra_scene_mesh/mesh"),
         "Class": "kimera_pgmo_rviz/MeshDisplay", "Cull Backfaces": True,
         "Enable Lighting": True, "Toggle Visibility All": True},
        display("Semantic graph", "MarkerArray", f"{namespace}/hydra_visualizer/graph"),
        display("Scenario draft", "MarkerArray", f"{namespace}/draft"),
        {"Class": "rviz_default_plugins/InteractiveMarkers", "Name": "Obstacle handles", "Enabled": True,
         "Interactive Markers Namespace": f"{namespace}/handles"},
    ]
    manager["Tools"] = [
        {"Class": "rviz_default_plugins/MoveCamera"},
        {"Class": "rviz_default_plugins/Interact"},
        {"Class": "rviz_default_plugins/SetInitialPose", "Topic": f"{namespace}/start_pose"},
        {"Class": "rviz_default_plugins/PublishPoint", "Topic": f"{namespace}/pick", "Single click": True},
    ]
    x, y = node.draft.world.robot.initial
    if not node.draft.source:
        pose = node.draft.data["initial_state"]["robot_pose"]
        x, y = pose["x"], pose["y"]
    manager["Views"]["Current"].update({
        "Class": "rviz_default_plugins/Orbit", "Pitch": 1.5, "Yaw": 1.57, "Distance": 15.0,
        "Focal Point": {"X": x, "Y": y, "Z": node.draft.world.elevation((x, y))},
    })
    path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return path


def planner_probe(path):
    from omniplanner_msgs.msg import RegionPlanStatus

    from ..io.results import RunRecorder
    from .planner_runner import heracles_session, planner_session, validate_plan

    scenario = load_scenario(path, visualization="none", simulator="minimalist")
    # Use status feedback even for drafts that have replanning switched off.
    scenario = replace(scenario, data={**scenario.data, "replanning": True})
    scratch = path.parent / "planner"
    recorder = RunRecorder(path.parent, Path.cwd(), scenario, scratch=scratch)
    executor = SingleThreadedExecutor()
    node = Node("scenario_editor_check")
    executor.add_node(node)
    try:
        pose = TransformStamped()
        pose.header.frame_id = scenario.world.frame
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.child_frame_id = f"{scenario.world.robot.name}/base_link"
        pose.transform.translation.x, pose.transform.translation.y = scenario.world.robot.initial
        pose.transform.translation.z = scenario.world.elevation(scenario.world.robot.initial)
        yaw = scenario.world.robot.yaw
        pose.transform.rotation.z, pose.transform.rotation.w = sin(yaw / 2), cos(yaw / 2)
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform(pose)
        with heracles_session(scenario, recorder.directory, lambda: None, logs=scratch / "logs") as (topic, check):
            with planner_session(scenario, node, executor, recorder, check, topic) as session:
                plans, statuses, _, wait, _, timing, _ = session

                def terminal():
                    return next((s for s in statuses if s.status in (
                        RegionPlanStatus.SATISFIED, RegionPlanStatus.UNSOLVABLE)), None)

                wait(lambda: plans or terminal(), 80, "goal check")
                if plans:
                    command = plans[0].command
                    validate_plan(command, scenario.world.robot.name)
                    plan = read_plan(command, scenario.world.frame)
                    (path.parent / "actions.json").write_text(json.dumps(asdict(plan)["actions"]), encoding="utf-8")
                    timing(command.plan_id, "planned")
                    result = f"Planner compiled {len(command.actions)} actions"
                else:
                    status = terminal()
                    timing(None, status.status)
                    result = ("Goal already satisfied" if status.status == RegionPlanStatus.SATISFIED
                              else "Planner found the goal unsolvable")
        (path.parent / "result.txt").write_text(result, encoding="utf-8")
    finally:
        recorder.trace.close()
        executor.shutdown()
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--dsg", type=Path)
    source.add_argument("--scenario", type=Path)
    source.add_argument("--probe", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--planner-check", action="store_true")
    parser.add_argument("--chat", action="store_true", help="start a chat draft from --dsg")
    parser.add_argument("--world-mode", choices=GENERATOR_MODES, help="generator for a new DSG draft")
    parser.add_argument("--footprint-radius-m", type=float, help="robot radius for a new DSG draft")
    args = parser.parse_args()
    if not args.dsg and (args.chat or args.world_mode is not None or args.footprint_radius_m is not None):
        parser.error("--chat, --world-mode and --footprint-radius-m require --dsg")
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node, rviz, temporary, directory = None, None, None, None
    handlers = {
        sig: signal.signal(sig, signal.default_int_handler)
        for sig in (signal.SIGINT, signal.SIGTERM)
    } if not args.probe else {}
    try:
        if args.probe:
            planner_probe(args.probe)
            return
        generation = {}
        if args.world_mode is not None:
            generation["mode"] = args.world_mode
        if args.footprint_radius_m is not None:
            generation["footprint_radius_m"] = args.footprint_radius_m
        draft = ScenarioDraft(dsg=args.dsg, scenario=args.scenario, chat=args.chat, world_generation=generation)
        temporary = TemporaryDirectory(prefix="scenario-editor-")
        directory = Path(temporary.name)
        node = ScenarioEditor(draft, directory, args.planner_check)
        config = rviz_config(node)
        with (directory / "rviz.log").open("w") as log:
            rviz = subprocess.Popen(
                ["rviz2", "-d", str(config), "--ros-args", "-r", f"__ns:={node.get_namespace()}"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                env={**os.environ, "ROS_LOG_DIR": str(directory), "XDG_CONFIG_HOME": str(directory),
                     "XDG_CACHE_HOME": str(directory / "cache")},
            )
        node.publish("Use 2D Pose Estimate for the start or Publish Point to pick a target")
        while rviz.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if any(process.poll() is not None for process in node.scene_processes):
                raise RuntimeError("Scene visualizer exited")
        if rviz.returncode:
            raise RuntimeError(f"RViz exited with {rviz.returncode}")
    except (InputError, OSError, RuntimeError) as error:
        if directory is not None:
            show_log_tails(directory)
        parser.exit(1, f"{error}\n")
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.probe is not None:
                stop(node.probe)
            node.close_scene()
            node.handles.shutdown()
            node.destroy_node()
        if rviz is not None:
            stop(rviz)
        rclpy.try_shutdown()
        if temporary is not None:
            export_diagnostics(directory, OUTPUT_ROOT, "scenario-editor", directory.name)
            temporary.cleanup()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    main()
