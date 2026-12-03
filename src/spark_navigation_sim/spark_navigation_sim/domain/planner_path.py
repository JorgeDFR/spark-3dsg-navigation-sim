"""Join consecutive planner paths and retain their original waypoint boundaries."""

from bisect import bisect_right
from dataclasses import replace


def merge_follow_actions(plan, world):
    actions = []
    waypoint_counts = []
    for action in plan.actions:
        previous = actions[-1] if actions else None
        if (
            previous is not None
            and previous.kind == action.kind == "FOLLOW"
            and not previous.invalid and not action.invalid
            and previous.points and action.points
            and previous.object_id == action.object_id
        ):
            end, start = previous.points[-1], action.points[0]
            if end == start or world.adjacent_segment(end, start) is not None:
                points = previous.points + action.points[int(end == start):]
                actions[-1] = replace(previous, points=points)
                waypoint_counts[-1].append(len(points))
                continue
        actions.append(action)
        waypoint_counts.append([len(action.points)])
    return replace(plan, actions=tuple(actions)), tuple(map(tuple, waypoint_counts))


def completed_source_actions(waypoint_counts, completed, reached_count=0):
    prefix = sum(map(len, waypoint_counts[:completed]))
    if completed < len(waypoint_counts):
        # A partial action can credit earlier segments without crediting its failed final segment.
        prefix += bisect_right(waypoint_counts[completed][:-1], reached_count)
    return prefix
