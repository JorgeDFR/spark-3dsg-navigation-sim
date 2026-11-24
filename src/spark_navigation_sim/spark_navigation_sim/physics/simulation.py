"""Translate DCIST actions to objectives evaluated against Gazebo feedback."""

from math import atan2, cos, dist, isfinite, sin

from ..domain.motion import STEP, Simulation, normalize
from ..domain.world import EPSILON
from .gait import BODY_HEIGHT


def project(point, left, right):
    vector = tuple(b - a for a, b in zip(left, right))
    length2 = sum(delta * delta for delta in vector)
    u = sum((p - a) * delta for p, a, delta in zip(point, left, vector)) / length2
    return tuple(a + delta * max(0.0, min(1.0, u)) for a, delta in zip(left, vector))


class GazeboSimulation(Simulation):
    """Use measured base and joint motion with virtual objects in the scene frame."""

    def __init__(self, world, events):
        super().__init__(world, events)
        self.motion_goal = None
        self.controller = None
        self.final_body_transform = None
        self.final_joint_positions = {}
        self.odom_time = None
        self.next_step_time = None
        self.last_step_sample = None
        self.planar_tolerance = min(world.robot.tolerance, 0.09)
        self.map_floor_z = world.elevation(self.point)

    @property
    def elevation(self):
        return self.map_floor_z

    def gazebo_target(self, target):
        x, y, z = target
        return x, y, z - self.elevation

    @property
    def body_transform(self):
        if self.controller is not None and self.controller.body_position is not None:
            return self.elevation + float(self.controller.body_position[2]), tuple(
                map(float, self.controller.body_rotation.as_quat())
            )
        if self.final_body_transform is not None:
            return self.final_body_transform
        return self.elevation + BODY_HEIGHT, (0.0, 0.0, sin(self.yaw / 2), cos(self.yaw / 2))

    def observe_base(self, point, yaw, stamp):
        self.odom_time = stamp
        if self.active is not None:
            self.distance += dist(self.point, point)
        self.point = point
        self.yaw = yaw
        if self.occupied_edge is not None:
            endpoints = [self.world.waypoints[name] for name in self.occupied_edge]
            nearest = project(point, *endpoints)
            self.map_floor_z = self.world.elevation(nearest, self.occupied_edge)

    def cancel(self, detail):
        super().cancel(detail)
        if self.controller is not None:
            self.controller.hold()

    def submit(self, plan):
        previous = self.active
        super().submit(plan)
        if self.active is plan and self.active is not previous:
            self.next_step_time = self.odom_time
            self.last_step_sample = None

    def _reset_action(self):
        super()._reset_action()
        self.motion_goal = None
        self.manipulation = None
        self.settle_pose = None
        self.segment_heading = None
        self.progress_pose = None

    def _validate(self, action):
        if action.kind != "FOLLOW" or action.invalid:
            return super()._validate(action)
        if not action.points:
            return "empty_path"
        if not all(isfinite(value) for point in action.points for value in point):
            return "non_finite_path"

        points = action.points
        first = points[0]
        # OmniPlanner prepends the measured start before the first graph waypoint.
        # Treat that sample as reached when both points are within settling tolerance.
        measured_prefix = (
            len(points) > 1
            and dist(self.point, first) <= self.planar_tolerance
            and self.world.adjacent_segment(first, first) is None
            and points[1] in self.world.waypoints.values()
            and dist(self.point, points[1]) <= self.planar_tolerance
            and dist(first, points[1]) <= self.planar_tolerance
        )
        if measured_prefix:
            self.route.append(None)
            points = points[1:]
            first = points[0]
        # Actual odometry drifts off infinitesimal route centerlines.
        # Authorize the first segment from the closest compatible projection.
        if dist(self.point, first) <= self.planar_tolerance:
            start = first
        else:
            candidates = []
            for edge in self.world.edges:
                left, right = (self.world.waypoints[name] for name in edge)
                nearest = project(self.point, left, right)
                if self.world.adjacent_segment(nearest, first) == edge:
                    candidates.append((dist(nearest, self.point), nearest))
            if not candidates or min(candidates)[0] > self.planar_tolerance:
                return "non_traversable_path"
            start = min(candidates)[1]
        for goal in points:
            edge = self.world.adjacent_segment(start, goal) if start != goal else None
            if start != goal and edge is None:
                return "non_traversable_path"
            self.route.append(edge)
            start = goal
        if measured_prefix:
            self.waypoint = 1
            self.reached.append(action.points[0])
        return ""

    def step(self):
        if self.active is None:
            return
        if not self.controller.healthy():
            self.fail("gazebo_feedback_lost_or_spot_fell")
            return
        if self.odom_time is None or self.odom_time == self.last_step_sample:
            return
        if self.next_step_time is None:
            self.next_step_time = self.odom_time
        if self.odom_time + EPSILON < self.next_step_time:
            return
        self.last_step_sample = self.odom_time
        self.next_step_time += STEP
        action = self._begin_step()
        if action is None:
            return
        if action.kind == "FOLLOW":
            self._follow(action)
        elif action.kind == "GAZE":
            self._gaze(action)
        else:
            if self.manipulation is None:
                self.manipulation = self.controller.start_manipulation(action)
            status, detail = self.manipulation.advance()
            if status == "FAILED":
                self.fail(detail)
            elif status == "SUCCESS":
                if action.kind == "PICK":
                    self.held_object = action.object_id
                    self.objects.pop(action.object_id, None)
                else:
                    self.objects[action.object_id] = action.target
                    self.held_object = None
                self._complete(status, detail)

    def _follow(self, action):
        goal = action.points[self.waypoint]
        edge = self.route[self.waypoint]
        if edge in self.world.blocked:
            self.prevented += 1
            self.stopped_tick = self.tick
            self.disturbance_tick = self.edge_blocked_at.get(edge)
            self.fail("blocked_path")
            return
        if edge is not None:
            nearest = project(self.point, *(self.world.waypoints[name] for name in edge))
            if dist(self.point, nearest) > self.world.robot.tolerance:
                self.fail("gazebo_left_route")
                return
            self.occupied_edge = edge
        remaining = dist(self.point, goal)
        if remaining > self.planar_tolerance:
            self.settle_pose = None
            if self.segment_heading is None:
                self.segment_heading = atan2(goal[1] - self.point[1], goal[0] - self.point[0])
            if self.progress_pose is None or remaining <= self.progress_pose[0] - 0.03:
                self.progress_pose = remaining, self.odom_time
            elif self.odom_time - self.progress_pose[1] >= 10.0:
                self.fail("gazebo_no_forward_progress")
                return
            self.motion_goal = (goal, self.segment_heading)
            return

        self.motion_goal = None
        if self.settle_pose is None or dist(self.point, self.settle_pose[0]) > self.planar_tolerance / 3:
            self.settle_pose = (self.point, self.odom_time)
            return
        if self.odom_time - self.settle_pose[1] >= 0.25:
            self.reached.append(goal)
            self.waypoint += 1
            self.settle_pose = self.segment_heading = self.progress_pose = None
            if self.waypoint == len(action.points):
                self._complete("SUCCESS", "waypoints_reached")

    def _gaze(self, action):
        delta = tuple(value - current for value, current in zip(action.target[:2], self.point))
        angle = atan2(delta[1], delta[0]) if dist(self.point, action.target[:2]) > EPSILON else self.yaw
        if abs(normalize(angle - self.yaw)) > 0.10:
            self.motion_goal = (None, angle)
            return
        if action.object_id:
            self.inspected.add(action.object_id)
        self._complete("SUCCESS", "inspection_completed")
