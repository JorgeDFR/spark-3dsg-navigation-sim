"""Validate ground chat goals and hold one candidate for operator approval."""

from .scenario_draft import parse_clauses, validate_clauses
from .scenario_schema import InputError


def validated_goal(goal, symbols):
    if not isinstance(goal, str) or len(goal) > 4096:
        raise InputError("Expected one PDDL goal expression of up to 4096 characters")
    clauses = parse_clauses(goal)
    if clauses is None:
        raise InputError("Use a supported PDDL predicate, negated predicate, or conjunction of these")
    validate_clauses(clauses, symbols)
    return clauses[0] if len(clauses) == 1 else f"(and {' '.join(clauses)})"


class PlanApproval:
    def __init__(self):
        self.pending = None

    def stage(self, plan):
        self.require_idle()
        self.pending = plan

    def require_idle(self):
        if self.pending is not None:
            raise InputError("A plan is already awaiting review. Enter /accept or /reject first.")

    def take(self, plan_id):
        if self.pending is None or self.pending.plan_id != plan_id:
            raise InputError("That plan is no longer awaiting review")
        plan = self.pending
        self.pending = None
        return plan
