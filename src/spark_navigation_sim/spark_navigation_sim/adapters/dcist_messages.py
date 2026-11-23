"""Translate DCIST's generated ROS message classes at the transport boundary."""

from math import isfinite, sqrt

from geometry_msgs.msg import Point, PoseStamped
from robot_executor_msgs.msg import ActionDoneMsg, ActionMsg, ActionResultMsg, ActionSequenceMsg

from ..domain.motion import Action, Plan, Result


def read_plan(msg, frame: str) -> Plan:
    actions = []
    for item in msg.actions:
        path = item.path
        points = []
        invalid = ""
        if item.action_type == ActionMsg.FOLLOW:
            if path.header.frame_id != frame or any(
                pose.header.frame_id not in ("", frame) for pose in path.poses
            ):
                invalid = "invalid_frame"
            else:
                for stamped in path.poses:
                    point = stamped.pose.position
                    q = stamped.pose.orientation
                    if not all(map(isfinite, (point.x, point.y, point.z, q.x, q.y, q.z, q.w))):
                        invalid = "non_finite_path"
                        break
                    if abs(point.z) > 1e-7:
                        invalid = "non_planar_path"
                        break
                    norm = sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
                    if abs(norm - 1.0) > 1e-6:
                        invalid = "invalid_orientation"
                        break
                    points.append((point.x, point.y))
        actions.append(Action(item.action_type, tuple(points), invalid, item.object_id))
    return Plan(msg.plan_id, msg.robot_name, tuple(actions))


def write_plan(plan: Plan, frame: str, stamp) -> ActionSequenceMsg:
    msg = ActionSequenceMsg(plan_id=plan.plan_id, robot_name=plan.robot)
    msg.header.stamp = stamp
    for action in plan.actions:
        item = ActionMsg(action_type=action.kind, object_id=action.object_id)
        if action.kind == ActionMsg.FOLLOW:
            item.path.header.frame_id = frame
            item.path.header.stamp = stamp
            for x, y in action.points:
                pose = PoseStamped()
                pose.header = item.path.header
                pose.pose.position = Point(x=x, y=y)
                pose.pose.orientation.w = 1.0
                item.path.poses.append(pose)
        msg.actions.append(item)
    return msg


def write_result(result: Result, stamp) -> ActionResultMsg:
    msg = ActionResultMsg(
        robot_name=result.robot, plan_id=result.plan_id, action_index=result.action_index,
        action_type=result.action_type, status=result.status, detail=result.detail,
    )
    msg.header.stamp = stamp
    return msg


def write_done(result: Result, stamp) -> ActionDoneMsg:
    msg = ActionDoneMsg(
        robot_name=result.robot, plan_id=result.plan_id, action_type=result.action_type,
        object_id=result.object_id, success=result.status == ActionResultMsg.STATUS_SUCCESS,
        points=[Point(x=x, y=y) for x, y in result.reached],
    )
    msg.header.stamp = stamp
    return msg
