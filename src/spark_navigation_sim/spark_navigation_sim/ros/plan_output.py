"""Readable, append-only terminal output for scenario plans."""

from rich.console import Console
from rich.table import Table
from rich.text import Text

from ..domain.motion import STEP, Action, Plan, Result

console = Console(highlight=False)
STATUS_STYLE = {"ACTIVE": "cyan", "SUCCESS": "green", "FAILED": "red", "PREEMPTED": "yellow"}


def coordinates(point) -> str:
    return "(" + ", ".join(f"{value:.2f}" for value in point) + ")"


def action_target(action: Action) -> str:
    if action.invalid:
        return action.invalid
    if action.points:
        return f"{len(action.points)} waypoints to {coordinates(action.points[-1])}"
    target = coordinates(action.target) if action.target is not None else ""
    return " ".join(filter(None, (action.object_id, target)))


def show_plan(plan: Plan) -> None:
    console.print(Text.assemble(("Plan ", "bold"), plan.plan_id, " for ", (plan.robot, "bold")),
                  soft_wrap=True)
    table = Table("Step", "Action", "Target", header_style="bold", box=None)
    for index, action in enumerate(plan.actions, 1):
        table.add_row(f"{index}/{len(plan.actions)}", Text(action.kind), Text(action_target(action)))
    console.print(table)


def show_active(index: int, total: int, action: Action, tick: int) -> None:
    show_transition(f"{index + 1}/{total}", "ACTIVE", action.kind, action.object_id, tick)


def show_result(result: Result, tick: int) -> None:
    show_transition(str(result.action_index + 1), result.status, result.action_type,
                    result.object_id, tick, result.detail)


def show_transition(step: str, status: str, kind: str, object_id: str, tick: int, detail: str = "") -> None:
    line = Text.assemble((f"  t={tick * STEP:6.1f}s  {step}  ", "dim"),
                         (status, STATUS_STYLE[status]), f" {kind}")
    if object_id:
        line.append(f" {object_id}")
    if detail:
        line.append(f" ({detail})")
    console.print(line, soft_wrap=True)
