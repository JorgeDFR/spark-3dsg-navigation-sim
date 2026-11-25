"""Translate DCIST's generated ROS message classes at the transport boundary."""

from math import isfinite, sqrt
from re import fullmatch

from geometry_msgs.msg import Point, PoseStamped
from robot_executor_msgs.msg import ActionDoneMsg, ActionMsg, ActionResultMsg, ActionSequenceMsg

from ..domain.motion import Action, Plan, Result


TASK_FIELDS = {
    ActionMsg.GAZE: ("gaze_frame", "gaze_point"),
    ActionMsg.PICK: ("pick_frame", "object_point"),
    ActionMsg.PLACE: ("place_frame", "object_point"),
}


def ground_planner_manipulation(plan: ActionSequenceMsg, graph, world) -> None:
    """Resolve the pinned planner's planar manipulation targets before execution."""
    # The planner emits the object waypoint for both PICK and PLACE. Resolve the
    # initial pickup from graph belief, then track any placements within the plan.
    placements = {}
    for item in plan.actions:
        if item.action_type not in (ActionMsg.PICK, ActionMsg.PLACE):
            continue
        frame_field, _ = TASK_FIELDS[item.action_type]
        target = item.object_point
        if getattr(item, frame_field) not in ("", world.frame) or not all(
            map(isfinite, (target.x, target.y, target.z))
        ):
            continue
        if item.action_type == ActionMsg.PLACE:
            if target.z == 0.0:
                target.z = world.elevation((target.x, target.y))
            placements[item.object_id] = target
        elif target.z == 0.0:
            if item.object_id in placements:
                item.object_point = placements[item.object_id]
                continue
            if not fullmatch(r"o[0-9]{1,17}", item.object_id):
                raise RuntimeError(f"OmniPlanner PICK has an invalid object ID: {item.object_id!r}")
            from spark_dsg import DsgLayers, NodeSymbol

            object_id = NodeSymbol("O", int(item.object_id[1:])).value
            node = graph.get_layer(DsgLayers.OBJECTS).find_node(object_id)
            if node is None:
                raise RuntimeError(f"OmniPlanner PICK references {item.object_id}, absent from the scene graph")
            x, y, z = map(float, node.attributes.position)
            item.object_point = Point(x=x, y=y, z=z)


def read_plan(msg, frame: str) -> Plan:
    actions = []
    for item in msg.actions:
        if item.action_type in TASK_FIELDS:
            frame_field, point_field = TASK_FIELDS[item.action_type]
            target = getattr(item, point_field)
            robot = item.robot_point
            # The pinned upstream converters omit these frame fields. The
            # executor contract interprets an omitted task frame in the world.
            invalid = "" if getattr(item, frame_field) in ("", frame) else "invalid_frame"
            actions.append(Action(
                item.action_type, invalid=invalid, object_id=item.object_id,
                robot_point=(robot.x, robot.y, robot.z), target=(target.x, target.y, target.z),
            ))
            continue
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
        elif action.kind in TASK_FIELDS:
            frame_field, point_field = TASK_FIELDS[action.kind]
            setattr(item, frame_field, frame)
            robot_x, robot_y, robot_z = map(float, action.robot_point)
            target_x, target_y, target_z = map(float, action.target)
            item.robot_point = Point(x=robot_x, y=robot_y, z=robot_z)
            setattr(item, point_field, Point(x=target_x, y=target_y, z=target_z))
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
