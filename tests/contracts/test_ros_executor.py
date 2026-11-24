"""Live ROS contracts with the installed, unmodified upstream messages."""

import os
import signal
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile
from robot_executor_msgs.msg import ActionDoneMsg, ActionResultMsg, ActionSequenceMsg
from tf2_ros import Buffer, TransformListener

from spark_navigation_sim.adapters.dcist_messages import write_plan
from spark_navigation_sim.domain.motion import Action, Plan

ROOT = Path(__file__).resolve().parents[2]
PREFIX = "/hilbert/nav_executor"


def spin_until(node, condition, timeout=8.0):
    end = time.monotonic() + timeout
    while not condition() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert condition(), "timed out waiting for ROS behavior"


def drain(node, duration=0.3):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


@pytest.fixture
def live(tmp_path):
    with (tmp_path / "executor.log").open("w+") as log:
        with subprocess.Popen(
            ["ros2", "run", "spark_navigation_sim", "executor", "tests/fixtures/scenarios/static_follow.yaml"],
            cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        ) as process:
            rclpy.init(args=[])
            node = Node("executor_contract")
            try:
                publisher = node.create_publisher(ActionSequenceMsg, f"{PREFIX}/action_sequence", 10)
                results = []
                done = []
                result_sub = node.create_subscription(
                    ActionResultMsg, f"{PREFIX}/action_result", results.append, QoSProfile(history=HistoryPolicy.KEEP_ALL)
                )
                done_sub = node.create_subscription(ActionDoneMsg, "/action_done", done.append, 10)
                buffer = Buffer()
                listener = TransformListener(buffer, node)
                spin_until(node, lambda: (
                    publisher.get_subscription_count() == 1
                    and result_sub.get_publisher_count() == 1
                    and done_sub.get_publisher_count() == 1
                    and buffer.can_transform("hilbert/map", "hilbert/base_link", rclpy.time.Time())
                ))
                yield node, publisher, results, done, buffer
                listener.unregister()
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
                # Terminate the CLI and its child even if discovery/assertions fail.
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                log.seek(0)
                print(log.read())


def send(node, publisher, plan, frame="hilbert/map"):
    publisher.publish(write_plan(plan, frame, node.get_clock().now().to_msg()))


def test_replacement_and_replay_have_one_terminal_result_per_action(live):
    node, publisher, results, done, buffer = live
    follow = Action("FOLLOW", ((1.0, 0.0), (1.0, 1.0)))
    active = Plan("old", "hilbert", (follow,) * 12)
    send(node, publisher, active)
    send(node, publisher, active)
    send(node, publisher, Plan("foreign", "other", (follow,)))

    def moved():
        tf = buffer.lookup_transform("hilbert/map", "hilbert/base_link", rclpy.time.Time())
        return tf.transform.translation.x

    spin_until(node, lambda: 0 < moved() < 1)
    assert not results
    replacement = Plan("new", "hilbert", (Action("FOLLOW", ((0.0, 0.0),)),))
    send(node, publisher, replacement)
    spin_until(node, lambda: len(results) == len(active.actions) + 1 and done)
    send(node, publisher, active)
    send(node, publisher, replacement)
    drain(node)
    assert [(r.plan_id, r.robot_name, r.action_index, r.status) for r in results] == [
        *(("old", "hilbert", index, ActionResultMsg.STATUS_PREEMPTED) for index in range(len(active.actions))),
        ("new", "hilbert", 0, ActionResultMsg.STATUS_SUCCESS),
    ]
    assert [(item.plan_id, item.success) for item in done] == [("new", True)]
    assert len(done[0].points) == 1 and done[0].points[0].x == 0.0
    assert moved() == 0.0


@pytest.mark.parametrize(("kind", "frame", "detail"), [
    ("FOLLOW", "other/map", "invalid_frame"),
    ("PICK", "hilbert/map", "missing_object_id"),
])
def test_invalid_actions_emit_failure_without_moving(live, kind, frame, detail):
    node, publisher, results, done, buffer = live
    action = Action(kind, ((1.0, 0.0),), robot_point=(0, 0, 0), target=(0, 0, 0))
    send(node, publisher, Plan("invalid", "hilbert", (action,)), frame)
    spin_until(node, lambda: results and done)
    drain(node)
    assert [(r.plan_id, r.action_type, r.action_index, r.status, r.detail) for r in results] == [
        ("invalid", kind, 0, ActionResultMsg.STATUS_FAILED, detail),
    ]
    assert len(done) == 1 and not done[0].success and not done[0].points
    tf = buffer.lookup_transform("hilbert/map", "hilbert/base_link", rclpy.time.Time())
    assert tf.transform.translation.x == tf.transform.translation.y == 0.0
