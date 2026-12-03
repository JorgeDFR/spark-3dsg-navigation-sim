"""Single-threaded navigation state machine driven by a fixed logical tick."""

from dataclasses import dataclass, replace
from itertools import pairwise
from bisect import bisect_right
from copy import copy
from math import atan2, dist, inf, isfinite, pi, tau

from .spline import LOOKAHEAD, bspline_path, corridor_contains_segment, project, rounded_turn
from .world import EPSILON, ObstacleEvent, World, XY, XYZ, on_segment

STEP = 0.1
MANIPULATION_REACH = 0.75
TASK_TICKS = {"GAZE": 10, "PICK": 20, "PLACE": 20}


def normalize(yaw: float) -> float:
    return (yaw + pi) % tau - pi


@dataclass(frozen=True)
class Action:
    kind: str
    points: tuple[XY, ...] = ()
    invalid: str = ""
    object_id: str = ""
    robot_point: XYZ | None = None
    target: XYZ | None = None


@dataclass(frozen=True)
class Plan:
    plan_id: str
    robot: str
    actions: tuple[Action, ...]


@dataclass(frozen=True)
class Result:
    plan_id: str
    robot: str
    action_index: int
    action_type: str
    status: str
    detail: str
    reached: tuple[XY, ...] = ()
    object_id: str = ""


class Simulation:
    def __init__(self, world: World, events: tuple[ObstacleEvent, ...] = (), *,
                 path_follower="waypoint", smoothness=0.0):
        self.path_follower = path_follower
        self.smoothness = smoothness
        self.spline_turns_completed = 0
        # Closures belong to this attempt, even when scenarios share the same layout.
        self.world = replace(world, obstacles=dict(world.obstacles))
        self.point = world.robot.initial
        self.yaw = normalize(world.robot.yaw)
        self.events = iter(events)
        self.next_event = next(self.events, None)
        self.tick = 0
        self.active: Plan | None = None
        self.index = 0
        self._reset_action()
        self.seen: set[str] = set()
        self.results: list[Result] = []
        self.plan_events: list[dict] = []
        self.world_events: list[dict] = []
        self.distance = 0.0
        self.prevented = 0
        self.invalid = 0
        self.stopped_tick: int | None = None
        self.disturbance_tick: int | None = None
        self.edge_blocked_at: dict = {}
        self.objects = dict(world.objects)
        self.held_object: str | None = None
        self.inspected: set[str] = set()
        self.occupied_edge = None
        self.commit_manipulation = None

    def submit(self, plan: Plan) -> None:
        reason = ""
        if plan.robot != self.world.robot.name:
            reason = "wrong_robot"
        elif not plan.plan_id or not plan.plan_id.isprintable() or any(
            char.isspace() for char in plan.plan_id
        ):
            reason = "invalid_plan_id"
        elif plan.plan_id in self.seen:
            reason = "duplicate_plan"
        elif not plan.actions:
            reason = "empty_plan"
        self.plan_events.append({"tick": self.tick, "plan_id": plan.plan_id,
                                 "robot": plan.robot, "reason": reason or "accepted"})
        if reason:
            self.invalid += reason != "duplicate_plan"
            return
        if self.active is not None:
            self.cancel("replaced_by_new_plan")
        self.seen.add(plan.plan_id)
        self.active = plan
        self.index = 0
        self._reset_action()

    def _reset_action(self) -> None:
        self.waypoint = 0
        self.task_ticks = 0
        self.reached: list[XY] = []
        self.validated = False
        self.route = []
        self.turn = self.bspline = None
        self.bspline_rejected = False
        self.skipped_turn = None

    def _complete(self, status: str, detail: str) -> None:
        plan = self.active
        action = plan.actions[self.index]
        self.results.append(Result(plan.plan_id, plan.robot, self.index, action.kind,
                                   status, detail, tuple(self.reached), action.object_id))
        self.index += 1
        if self.index == len(plan.actions):
            self.active = None
        self._reset_action()

    def cancel(self, detail: str) -> None:
        while self.active is not None:
            self._complete("PREEMPTED", detail)

    def fail(self, detail: str) -> None:
        self._complete("FAILED", detail)
        self.cancel("prior_action_failed")

    def _validate(self, action: Action) -> str:
        if action.kind not in ("FOLLOW", "GAZE", "PICK", "PLACE"):
            return "unsupported_action"
        if action.invalid:
            return action.invalid
        if action.kind != "FOLLOW":
            return self._validate_task(action)
        if not action.points:
            return "empty_path"
        if any(not all(map(isfinite, point)) for point in action.points):
            return "non_finite_path"
        occupied = self.occupied_edge
        for start, goal in pairwise((self.point, *action.points)):
            if start == goal:
                self.route.append(None)
                continue
            edge = occupied if occupied is not None else self.world.adjacent_segment(start, goal)
            if edge is None:
                return "non_traversable_path"
            left, right = (self.world.waypoints[name] for name in edge)
            if not on_segment(goal, left, right):
                return "non_traversable_path"
            occupied = None if goal in (left, right) else edge
            self.route.append(edge)
        return ""

    def _validate_task(self, action: Action) -> str:
        if action.target is None or action.robot_point is None:
            return "invalid_target"
        if not all(map(isfinite, (*action.target, *action.robot_point))):
            return "invalid_target"
        if action.kind == "GAZE":
            return ""
        if not action.object_id:
            return "missing_object_id"
        if dist(self.point, action.robot_point[:2]) > self.world.robot.tolerance:
            return "robot_off_action_pose"
        if dist((*self.point, self.elevation), action.target) > MANIPULATION_REACH:
            return "object_out_of_reach"
        if action.kind == "PLACE":
            return "" if self.held_object == action.object_id else "object_not_held"
        if self.held_object is not None:
            return "gripper_occupied"
        if action.object_id not in self.objects:
            return "unknown_object"
        if dist(self.objects[action.object_id], action.target) > self.world.robot.tolerance:
            return "object_target_mismatch"
        return ""

    @property
    def elevation(self) -> float:
        if self.smoothness and self.occupied_edge is not None:
            point = project(self.point, *(self.world.waypoints[name] for name in self.occupied_edge))
            return self.world.elevation(point, self.occupied_edge)
        return self.world.elevation(self.point, self.occupied_edge)

    @property
    def held_object_position(self):
        return (*self.point, self.elevation + 0.65)

    def _blocked(self, edge=None):
        self.prevented += 1
        self.stopped_tick = self.tick
        self.disturbance_tick = self.edge_blocked_at.get(edge)
        self.fail("blocked_path")

    @property
    def spline_clearance(self):
        certified = self.world.certified_clearance_radius
        if certified is None:
            return inf
        return min(self.world.robot.tolerance, certified - self.world.robot.radius)

    def _spline_elevation(self, point, segments):
        def nearest(segment):
            projected = project(point, *segment)
            return dist(point, projected), projected, segment

        _, projected, (start, end) = min(map(nearest, segments), key=lambda candidate: candidate[0])
        fraction = dist(start, projected) / dist(start, end)
        low, high = self.world.elevation(start), self.world.elevation(end)
        return low + fraction * (high - low)

    def _planned_bspline(self, action):
        points = action.points
        edges = [self.world.adjacent_segment(a, b) if a != b else None for a, b in zip(points, points[1:])]
        if None in edges or any(edge in self.world.blocked for edge in edges):
            return None
        heights = [self.world.elevation(point) for point in points]
        if isfinite(self.spline_clearance) and max(heights) - min(heights) > EPSILON:
            return None
        return bspline_path(points, self.smoothness, self.spline_clearance)

    def _spline_obstacle_blocks(self, target, segments):
        if self.world.obstacles:
            start_xyz = (*self.point, self._spline_elevation(self.point, segments))
            target_xyz = (*target, self._spline_elevation(target, segments))
            if any(replace(box, expansion_m=max(box.expansion_m, self.world.robot.radius)).intersects(
                start_xyz, target_xyz
            ) for box in self.world.obstacles.values()):
                return True
        return False

    def _planned_turn(self, action, i, incoming, outgoing):
        if (incoming is None or outgoing is None
                or incoming in self.world.blocked or outgoing in self.world.blocked):
            return None
        before, corner, after = action.points[i - 1:i + 2]
        # A finite certificate only validates flat turns. Without a certificate,
        # the spline uses the projected route elevation for display and obstacle checks.
        heights = [self.world.elevation(p, e) for p, e in ((before, incoming), (corner, incoming),
                                                         (after, outgoing))]
        if isfinite(self.spline_clearance) and max(heights) - min(heights) > EPSILON:
            return None
        return rounded_turn(before, corner, after, self.smoothness, self.spline_clearance)

    def follow_path(self, action, *, current=False):
        if not self.smoothness:
            return self._waypoint_path(action, current=current)
        if self.path_follower == "bspline":
            fit = self.bspline if current else None
            if fit is None and not (current and self.bspline_rejected):
                fit = self._planned_bspline(action)
            if fit is None:
                return self._waypoint_path(action, current=current)
            spline, _ = fit
            start = bisect_right(spline.lengths, spline.progress) if current and self.bspline else 0
            segments = tuple(zip(action.points, action.points[1:]))
            path = [(*xy, self._spline_elevation(xy, segments)) for xy in spline.samples[start:]]
            return [(*self.point, self.elevation), *path] if current else path
        first = self.waypoint if current else 0
        path = [(*self.point, self.elevation)] if current else []
        for i in range(first, len(action.points)):
            corner = action.points[i]
            turn = None
            start = 0
            if 0 < i < len(action.points) - 1:
                before, after = action.points[i - 1], action.points[i + 1]
                if current and i == first and self.turn is not None:
                    turn = self.turn
                    start = bisect_right(turn.lengths, turn.progress)
                elif not (current and self.skipped_turn == i):
                    incoming = self.world.adjacent_segment(before, corner) if before != corner else None
                    outgoing = self.world.adjacent_segment(corner, after) if corner != after else None
                    turn = self._planned_turn(action, i, incoming, outgoing)
            if turn is None:
                path.append((*corner, self.world.elevation(corner)))
            else:
                segments = ((before, corner), (corner, after))
                path.extend((*xy, self._spline_elevation(xy, segments)) for xy in turn.samples[start:])
        return path

    def _waypoint_path(self, action, *, current=False):
        points = action.points[self.waypoint:] if current else action.points
        path = [(*xy, self.world.elevation(xy)) for xy in points]
        return [(*self.point, self.elevation), *path] if current else path

    def _advance_task(self, action: Action) -> None:
        if action.kind == "GAZE":
            dx, dy = action.target[0] - self.point[0], action.target[1] - self.point[1]
            if dist(self.point, action.target[:2]) > EPSILON:
                turn = normalize(atan2(dy, dx) - self.yaw)
                limit = self.world.robot.angular_speed * STEP
                self.yaw = normalize(self.yaw + max(-limit, min(turn, limit)))
                if abs(turn) > EPSILON:
                    self.task_ticks = 0
                    return
            self._wait_for_gaze(action)
            return

        self.task_ticks += 1
        if self.task_ticks >= TASK_TICKS[action.kind]:
            self._complete_manipulation(action, "object_picked" if action.kind == "PICK" else "object_placed")

    def _wait_for_gaze(self, action):
        self.task_ticks += 1
        if self.task_ticks >= TASK_TICKS["GAZE"]:
            if action.object_id:
                self.inspected.add(action.object_id)
            self._complete("SUCCESS", "inspection_completed")

    def _complete_manipulation(self, action: Action, detail: str) -> None:
        if self.commit_manipulation is not None:
            self.commit_manipulation(action)
        if action.kind == "PICK":
            self.held_object = action.object_id
            self.objects.pop(action.object_id, None)
        else:
            self.objects[action.object_id] = action.target
            self.held_object = None
        self._complete("SUCCESS", detail)

    def step(self) -> None:
        action = self._begin_step()
        if action is None:
            return
        if action.kind != "FOLLOW":
            self._advance_task(action)
            return
        if self.turn is not None or self.bspline is not None or not self._mark_waypoints(action):
            self._follow(action)

    def _begin_step(self) -> Action | None:
        if self.active is None:
            return None
        self.tick += 1
        while self.next_event is not None and self.next_event.tick == self.tick:
            previous = self.world.blocked
            self.world_events.append(self.world.apply(self.next_event))
            for edge in self.world.blocked - previous:
                self.edge_blocked_at[edge] = self.tick
            for edge in previous - self.world.blocked:
                self.edge_blocked_at.pop(edge, None)
            self.next_event = next(self.events, None)

        action = self.active.actions[self.index]
        if not self.validated:
            reason = self._validate(action)
            if reason:
                self.invalid += 1
                self.fail(reason)
                return None
            self.validated = True
        return action

    def _follow(self, action: Action) -> None:
        goal = action.points[self.waypoint]
        edge = self.route[self.waypoint]
        if edge in self.world.blocked:
            self._blocked(edge)
            return

        if self.smoothness:
            # A stopped curve may leave the robot to one side of its occupied edge.
            if self.turn is None and self.bspline is None and self.occupied_edge is not None:
                segment = tuple(self.world.waypoints[name] for name in self.occupied_edge)
                projected = project(self.point, *segment)
                if dist(self.point, projected) > EPSILON:
                    self._recover_to_edge(projected, segment)
                    return
            if self.path_follower == "bspline" and self._follow_bspline(action):
                return
            if self.path_follower == "bezier" and self._follow_spline(action, edge):
                return

        self._move_on_edge(goal, edge)
        if self.active is not None:
            self._mark_waypoints(action)

    def _turn_toward(self, point):
        robot = self.world.robot
        dx, dy = point[0] - self.point[0], point[1] - self.point[1]
        turn = normalize(atan2(dy, dx) - self.yaw)
        turn_limit = robot.angular_speed * STEP
        self.yaw = normalize(self.yaw + max(-turn_limit, min(turn, turn_limit)))
        return abs(turn) <= turn_limit + EPSILON

    def _next_point(self, goal):
        remaining = dist(self.point, goal)
        step = min(remaining, self.world.robot.linear_speed * STEP)
        if step == remaining:
            return goal
        return tuple(start + step * (end - start) / remaining for start, end in zip(self.point, goal))

    def _move_on_edge(self, goal, edge):
        if not self._turn_toward(goal):
            return
        candidate = self._next_point(goal)
        left, right = (self.world.waypoints[name] for name in edge)
        if not on_segment(candidate, left, right):
            self.prevented += 1
            self.fail("non_traversable_increment")
            return
        self.distance += dist(self.point, candidate)
        self.point = candidate
        self.occupied_edge = None if candidate in (left, right) else edge

    def _recover_to_edge(self, projected, segment):
        if self.occupied_edge in self.world.blocked:
            self._blocked(self.occupied_edge)
            return
        self._move_in_corridor(self._next_point(projected), (segment,))

    def _move_in_corridor(self, target, segments):
        if self._spline_obstacle_blocks(target, segments):
            self._blocked()
            return False
        if not corridor_contains_segment(self.point, target, segments, self.spline_clearance):
            self.fail("left_spline_corridor")
            return False
        if target != self.point and not self._turn_toward(target):
            return False
        self.distance += dist(self.point, target)
        self.point = target
        return True

    def _advance_curve(self, path, segments):
        stride = min(LOOKAHEAD, self.world.robot.linear_speed * STEP)
        progress = min(path.lengths[-1], path.progress + stride)
        target = path.exit if progress == path.lengths[-1] else path.sampled_point(progress)
        if not self._move_in_corridor(target, segments):
            return False
        path.progress = progress
        path.parameter = path._parameter(progress)
        return True

    def _follow_bspline(self, action):
        if self.waypoint == 0 or self.bspline_rejected:
            return False
        if self.bspline is None:
            fit = self._planned_bspline(action)
            if self.waypoint != 1 or fit is None:
                self.bspline_rejected = True
                return False
            path, guides = fit
            self.bspline = copy(path), guides

        path, guides = self.bspline
        for edge in self.route[max(1, self.waypoint - 1):]:
            if edge in self.world.blocked:
                self._blocked(edge)
                return True
        segments = tuple(pairwise(action.points))
        if self._advance_curve(path, segments):
            while self.waypoint < len(action.points) - 1 and path.parameter >= guides[self.waypoint]:
                self.reached.append(action.points[self.waypoint])
                self.waypoint += 1
            self.occupied_edge = self.route[self.waypoint]
            if path.progress == path.lengths[-1]:
                self.reached.extend(action.points[self.waypoint:])
                self.occupied_edge = None if self.point in self.world.waypoints.values() else self.route[-1]
                self.spline_turns_completed += 1
                self._complete("SUCCESS", "waypoints_reached")
        return True

    def _follow_spline(self, action, incoming):
        i = self.waypoint
        if i == 0 or i + 1 == len(action.points):
            return False
        outgoing = self.route[i + 1]
        before, corner, after = action.points[i - 1:i + 2]
        segments = ((before, corner), (corner, after))
        if self.turn is None:
            turn = self._planned_turn(action, i, incoming, outgoing)
            if turn is None:
                return False
            if dist(self.point, corner) < dist(turn.entry, corner) - EPSILON:
                return False
            if self.point != turn.entry:
                self._move_on_edge(turn.entry, incoming)
                return True
            self.turn = turn
        elif outgoing in self.world.blocked:
            self._blocked(outgoing)
            return True

        if self._advance_curve(self.turn, segments):
            nearest = min(range(2), key=lambda index: dist(self.point, project(self.point, *segments[index])))
            self.occupied_edge = (incoming, outgoing)[nearest]
            if self.turn.progress == self.turn.lengths[-1]:
                self.reached.append(corner)
                self.waypoint += 1
                self.occupied_edge = outgoing
                self.spline_turns_completed += 1
                self.turn = None
        return True

    def _mark_waypoints(self, action: Action) -> bool:
        while self.waypoint < len(action.points) and self.point == action.points[self.waypoint]:
            self.reached.append(self.point)
            self.waypoint += 1
        if self.waypoint == len(action.points):
            self._complete("SUCCESS", "waypoints_reached")
            return True
        return False
