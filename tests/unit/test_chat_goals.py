from types import SimpleNamespace

import pytest

from spark_navigation_sim.io.chat_goals import PlanApproval, validated_goal
from spark_navigation_sim.io.scenario_schema import InputError


def test_chat_goal_is_canonical_and_grounded():
    symbols = {"place": {"p1"}, "object": {"o2"}, "region": {"r3"}}
    assert validated_goal("(AND (At-Place P1) (not (suspicious O2)))", symbols) == (
        "(and (at-place p1) (not (suspicious o2)))"
    )
    for invalid in (
        "(at-place r3)", "(at-place p7)", "(at-place ?p)", "(charging o2)",
        "(or (at-place p1) (in-region r3))", "(and)", "(at-place p1) (holding o2)",
    ):
        with pytest.raises(InputError):
            validated_goal(invalid, symbols)


def test_approval_consumes_only_the_matching_candidate_once():
    gate = PlanApproval()
    first = SimpleNamespace(plan_id="first")
    second = SimpleNamespace(plan_id="second")
    gate.stage(first)
    with pytest.raises(InputError, match="already awaiting"):
        gate.stage(second)
    with pytest.raises(InputError, match="no longer"):
        gate.take("second")
    assert gate.take("first") is first
    gate.stage(second)
    with pytest.raises(InputError, match="no longer"):
        gate.take("first")
    assert gate.take("second") is second
    with pytest.raises(InputError, match="no longer"):
        gate.take("second")
