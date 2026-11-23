"""Single-threaded navigation state machine driven by a fixed logical tick."""

from dataclasses import dataclass
from itertools import pairwise
from math import atan2, dist, isfinite, pi, tau

from .world import EPSILON, Event, World, XY

STEP = 0.1


def normalize(yaw: float) -> float:
    return (yaw + pi) % tau - pi


@dataclass(frozen=True)
class Action:
    kind: str
    points: tuple[XY, ...] = ()
    invalid: str = ""
    object_id: str = ""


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
    def __init__(self, world: World, events: tuple[Event, ...] = ()):
        self.world = world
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
        self.reached: list[XY] = []
        self.validated = False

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
        if action.kind != "FOLLOW":
            return "unsupported_action"
        if action.invalid:
            return action.invalid
        if not action.points:
            return "empty_path"
        if any(not all(map(isfinite, point)) for point in action.points):
            return "non_finite_path"
        for start, goal in pairwise((self.point, *action.points)):
            if start != goal and self.world.adjacent_segment(start, goal) is None:
                return "non_traversable_path"
        return ""

    def step(self) -> None:
        if self.active is None:
            return
        self.tick += 1
        while self.next_event is not None and self.next_event.tick == self.tick:
            event = self.next_event
            change = self.world.apply(event)
            self.world_events.append(change)
            if change["new"] and not change["old"]:
                self.edge_blocked_at[event.edge] = self.tick
            if not change["new"]:
                self.edge_blocked_at.pop(event.edge, None)
            self.next_event = next(self.events, None)

        action = self.active.actions[self.index]
        if not self.validated:
            reason = self._validate(action)
            if reason:
                self.invalid += 1
                self.fail(reason)
                return
            self.validated = True
        if self._mark_waypoints(action):
            return

        goal = action.points[self.waypoint]
        edge = self.world.adjacent_segment(self.point, goal)
        if edge in self.world.blocked:
            self.prevented += 1
            self.stopped_tick = self.tick
            self.disturbance_tick = self.edge_blocked_at.get(edge)
            self.fail("blocked_path")
            return

        robot = self.world.robot
        dx, dy = goal[0] - self.point[0], goal[1] - self.point[1]
        turn = normalize(atan2(dy, dx) - self.yaw)
        turn_limit = robot.angular_speed * STEP
        self.yaw = normalize(self.yaw + max(-turn_limit, min(turn, turn_limit)))
        if abs(turn) > turn_limit + EPSILON:
            return
        remaining = dist(self.point, goal)
        step = min(remaining, robot.linear_speed * STEP)
        candidate = goal if step == remaining else (
            self.point[0] + step * dx / remaining, self.point[1] + step * dy / remaining
        )
        if self.world.adjacent_segment(self.point, candidate) is None:
            self.prevented += 1
            self.fail("non_traversable_increment")
            return
        self.distance += dist(self.point, candidate)
        self.point = candidate
        self._mark_waypoints(action)

    def _mark_waypoints(self, action: Action) -> bool:
        while self.waypoint < len(action.points) and self.point == action.points[self.waypoint]:
            self.reached.append(self.point)
            self.waypoint += 1
        if self.waypoint == len(action.points):
            self._complete("SUCCESS", "waypoints_reached")
            return True
        return False
