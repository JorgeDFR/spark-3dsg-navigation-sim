"""Translate DCIST actions to objectives evaluated against Gazebo feedback."""

from bisect import bisect_right
from copy import copy
from dataclasses import replace
from math import atan2, cos, dist, inf, isfinite, sin

from ..domain.motion import STEP, Simulation, normalize
from ..domain.world import EPSILON
from .gait import BODY_HEIGHT
from .limits import load_physics_limits
from .spline import LOOKAHEAD, bspline_path, corridor_contains_segment, project, rounded_turn


class GazeboSimulation(Simulation):
    """Use measured base and joint motion with virtual objects in the scene frame."""

    def __init__(self, world, events, *, smoothness=0.0, path_follower="bezier", speed_limits=None):
        self.manipulation = None
        self.smoothness = smoothness
        self.path_follower = path_follower
        self.spline_turns_completed = 0
        self.speed_limits = (speed_limits or load_physics_limits()).capped_by(world.robot)
        self.peak_linear_speed = self.peak_angular_speed = 0.0
        super().__init__(world, events)
        self.motion_goal = None
        self.controller = None
        self.final_body_transform = None
        self.final_joint_positions = {}
        self.final_held_object_position = None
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
    def held_object_position(self):
        if self.manipulation is not None and self.manipulation.released:
            x, y, z = self.manipulation.target
            return x, y, z + self.elevation
        if self.controller is not None and self.controller.healthy():
            x, y, z = self.controller.grasp_point()
            return x, y, z + self.elevation
        return self.final_held_object_position or super().held_object_position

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
        if self.active is not None:
            delta = dist(self.point, point)
            self.distance += delta
            if self.odom_time is not None and stamp > self.odom_time:
                dt = stamp - self.odom_time
                self.peak_linear_speed = max(self.peak_linear_speed, delta / dt)
                self.peak_angular_speed = max(self.peak_angular_speed, abs(normalize(yaw - self.yaw)) / dt)
        self.odom_time = stamp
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
        if self.manipulation is not None and self.controller is not None:
            self.controller.body_crouch_target = 0.0
        self.manipulation = None
        self.settle_pose = None
        self.segment_heading = None
        self.progress_pose = None
        self.turn = None
        self.bspline = None
        self.bspline_rejected = False
        self.skipped_turn = None
        self.motion_speed = None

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
                self._complete_manipulation(action, detail)

    def _follow(self, action):
        goal = action.points[self.waypoint]
        edge = self.route[self.waypoint]
        if edge in self.world.blocked:
            self._blocked(edge)
            return
        if self.smoothness:
            if self.path_follower == "bspline":
                if self._follow_bspline(action):
                    return
            elif self._follow_spline(action, edge):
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
            if not self._check_progress(remaining):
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

    def _blocked(self, edge=None):
        self.prevented += 1
        self.stopped_tick = self.tick
        self.disturbance_tick = self.edge_blocked_at.get(edge)
        self.fail("blocked_path")

    def _check_progress(self, remaining):
        if self.progress_pose is None or remaining <= self.progress_pose[0] - 0.03:
            self.progress_pose = remaining, self.odom_time
        elif self.odom_time - self.progress_pose[1] >= 10.0:
            self.fail("gazebo_no_forward_progress")
            return False
        return True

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

    def _follow_bspline(self, action):
        if self.waypoint == 0 or self.bspline_rejected:
            return False
        starting = self.bspline is None
        if starting:
            fit = self._planned_bspline(action)
            if fit is None:
                self.bspline_rejected = True
                return False
            path, guides = fit
            self.bspline = copy(path), guides
        path, guides = self.bspline
        for edge in self.route[max(1, self.waypoint - 1):]:
            if edge in self.world.blocked:
                self._blocked(edge)
                return True

        segments = tuple(zip(action.points, action.points[1:]))
        target, heading, speed = path.command(self.point, self.speed_limits)
        if not self._check_spline_command(target, segments, allow_fallback=starting):
            if starting and self.active is not None and self.active.actions[self.index] is action:
                self.bspline = None
                self.bspline_rejected = True
                return False
            return True

        last = len(action.points) - 1
        while self.waypoint < last and path.parameter >= guides[self.waypoint]:
            self.reached.append(action.points[self.waypoint])
            self.waypoint += 1
        self.occupied_edge = self.route[self.waypoint]
        remaining = path.lengths[-1] - path.progress
        if remaining <= self.planar_tolerance and dist(self.point, path.exit) <= self.planar_tolerance:
            self.reached.extend(action.points[self.waypoint:last])
            self.waypoint = last
            self.bspline = None
            self.bspline_rejected = True
            self.spline_turns_completed += 1
            self.motion_speed = self.progress_pose = None
            self.motion_goal = None
            return True
        if self._check_progress(remaining):
            self.motion_goal = target, heading
            self.motion_speed = speed
        return True

    def _check_spline_command(self, target, segments, *, allow_fallback=False):
        if self.world.obstacles:
            start_xyz = (*self.point, self._spline_elevation(self.point, segments))
            target_xyz = (*target, self._spline_elevation(target, segments))
            if any(replace(box, expansion_m=max(box.expansion_m, self.world.robot.radius)).intersects(
                start_xyz, target_xyz
            ) for box in self.world.obstacles.values()):
                self._blocked()
                return False
        if corridor_contains_segment(self.point, target, segments, self.spline_clearance):
            return True
        if not allow_fallback:
            self.fail("gazebo_left_spline_corridor")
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
            return super().follow_path(action, current=current)
        if self.path_follower == "bspline":
            fit = self.bspline if current else None
            if fit is None and not (current and self.bspline_rejected):
                fit = self._planned_bspline(action)
            if fit is None:
                return super().follow_path(action, current=current)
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

    def _follow_spline(self, action, incoming):
        i = self.waypoint
        if i == 0 or i + 1 == len(action.points) or self.skipped_turn == i:
            return False
        outgoing = self.route[i + 1]
        before, corner, after = action.points[i - 1:i + 2]
        segments = ((before, corner), (corner, after))
        if self.turn is None:
            turn = self._planned_turn(action, i, incoming, outgoing)
            if turn is None or dist(self.point, turn.entry) > LOOKAHEAD:
                return False
        else:
            turn = self.turn
            if outgoing in self.world.blocked:
                self._blocked(outgoing)
                return True

        target, heading, speed = turn.command(self.point, self.speed_limits)
        if not self._check_spline_command(target, segments, allow_fallback=self.turn is None):
            if self.active is None or self.active.actions[self.index] is not action or self.turn is not None:
                return True
            self.skipped_turn = i
            return False

        if self.turn is None:
            self.turn = turn
            self.progress_pose = None
            self.settle_pose = None
        self.occupied_edge = min((incoming, outgoing), key=lambda edge: dist(
            self.point, project(self.point, *(self.world.waypoints[name] for name in edge))
        ))
        remaining = turn.lengths[-1] - turn.progress
        if not self._check_progress(remaining):
            return True
        self.motion_goal = (target, heading)
        self.motion_speed = speed
        if remaining <= 0.02 and dist(self.point, turn.exit) <= 0.03:
            self.spline_turns_completed += 1
            self.reached.append(corner)
            self.waypoint += 1
            self.occupied_edge = outgoing
            self.turn = self.progress_pose = self.segment_heading = self.motion_speed = None
        return True

    def _gaze(self, action):
        delta = tuple(value - current for value, current in zip(action.target[:2], self.point))
        angle = atan2(delta[1], delta[0]) if dist(self.point, action.target[:2]) > EPSILON else self.yaw
        if abs(normalize(angle - self.yaw)) > 0.10:
            self.motion_goal = (None, angle)
            return
        if action.object_id:
            self.inspected.add(action.object_id)
        self._complete("SUCCESS", "inspection_completed")
