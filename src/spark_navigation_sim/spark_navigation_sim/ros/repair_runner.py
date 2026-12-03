"""Forward Omniplanner replacements while one simulated mission stays live."""

from math import dist

from omniplanner_msgs.msg import RegionPlanStatus, RegionReplanRequest
from robot_executor_msgs.msg import ActionResultMsg
from spark_dsg import NodeSymbol

from ..adapters.dcist_messages import read_plan
from ..domain.motion import STEP
from ..domain.planner_path import completed_source_actions
from .executor_node import RESULT_QOS
from .planner_runner import planner_session, validate_plan


def graph_symbol(scenario, waypoint):
    value = scenario.world_data["navigation"]["waypoints"][waypoint].get("dsg_node")
    if value is None:
        raise RuntimeError(f"Waypoint {waypoint} has no DSG binding")
    return NodeSymbol(int(value)).str(True).lower()


def outcome(scenario, success, reason):
    terminal = "SUCCESS" if success else "FAILED"
    expected = scenario.data.get("expected")
    passed = success if expected is None else (terminal, reason) == (
        expected["terminal_status"], expected["reason"],
    )
    return {
        "scenario_outcome": "PASS" if passed else "FAIL",
        "mission_completion_success": success,
        "terminal_status": terminal,
        "reason": reason,
    }


def run_repair_mission(scenario, robot, node, publisher, recorder, check_running, graph_topic, executor):
    sim = robot.sim
    received = {}
    recorder.start_position_error = dist(sim.world.robot.initial, sim.point)

    def receive(result):
        if result.robot_name == sim.world.robot.name:
            received.setdefault(result.plan_id, {})[result.action_index] = result

    node.create_subscription(
        ActionResultMsg, f"{node.get_namespace()}/nav_executor/action_result", receive, RESULT_QOS,
    )
    with planner_session(scenario, node, executor, recorder, check_running, graph_topic,
                         held_object=lambda: sim.held_object) as session:
        plans, statuses, requests, wait, send, report_timing, _ = session
        wait(publisher.get_subscription_count, 10, "executor command subscription discovery")
        old_plan_id = ""
        while True:
            def terminal_status():
                return next((status for status in statuses
                             if status.robot_id == sim.world.robot.name and status.plan_id == old_plan_id
                             and status.status != RegionPlanStatus.INVALIDATED), None)

            wait(lambda: plans or terminal_status(), 80, "PDDL solve")
            status = terminal_status()
            if status is not None:
                report_timing(None, status.status)
                return outcome(scenario, status.status == RegionPlanStatus.SATISFIED, status.status)

            prepared = plans.pop(0)
            command = prepared.command
            report_timing(command.plan_id, "planned")
            validate_plan(command, sim.world.robot.name)
            plan = read_plan(command, sim.world.frame)
            recorder.resolved_plan(plan)
            robot.expected_plan_id = plan.plan_id
            robot.accept_commands = True
            publisher.publish(command)
            results = received.setdefault(plan.plan_id, {})

            def invalidated():
                return next((status for status in statuses if status.plan_id == plan.plan_id
                             and status.robot_id == plan.robot and status.status == RegionPlanStatus.INVALIDATED), None)

            def failed():
                return next((result for result in results.values()
                             if result.status == ActionResultMsg.STATUS_FAILED), None)

            budget = max(0, scenario.max_ticks - sim.tick) * STEP
            if scenario.settings.simulator == "physics":
                budget *= 3
            wait(lambda: len(results) >= len(plan.actions) or failed() or invalidated(),
                 budget + 10, "plan execution")
            if len(results) == len(plan.actions) and all(
                result.status == ActionResultMsg.STATUS_SUCCESS for result in results.values()
            ):
                return outcome(scenario, True, results[len(plan.actions) - 1].detail)

            failure = failed()
            reason = failure.detail if failure is not None else (
                invalidated().reason if invalidated() else "execution_preempted"
            )
            # If feedback about a failed motion arrived first on the planner status topic,
            # the executor already committed the terminal reason locally.
            attempt_failure = next((r for r in reversed(sim.results)
                                    if r.plan_id == plan.plan_id and r.status == "FAILED"), None)
            if attempt_failure is not None:
                reason = attempt_failure.detail
            if reason in ("scenario_timeout", "execution_preempted"):
                return outcome(scenario, False, reason)
            if sim.occupied_edge in sim.world.blocked:
                return outcome(scenario, False, "blocked_while_on_edge")

            robot.accept_commands = False
            sim.cancel("replanning")
            robot.publish_results()
            old_plan_id = plan.plan_id
            plan_results = [result for result in sim.results if result.plan_id == plan.plan_id]
            partial = next((result for result in plan_results if result.status != "SUCCESS"), None)
            completed = sum(result.status == "SUCCESS" for result in plan_results)
            prefix = completed_source_actions(prepared.waypoint_counts, completed,
                                              len(partial.reached) if partial is not None else 0)
            reached = [graph_symbol(scenario, name) for name, point in sim.world.waypoints.items()
                       if partial is not None and point in partial.reached]
            blocked = [(graph_symbol(scenario, left), graph_symbol(scenario, right))
                       for left, right in sorted(sim.world.blocked)]
            send(requests, RegionReplanRequest(
                robot_id=plan.robot, plan_id=old_plan_id, reason=reason, completed_actions=prefix,
                blocked_sources=[a for a, _ in blocked], blocked_targets=[b for _, b in blocked],
                reached_places=reached,
            ), reason)
