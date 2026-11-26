"""Readable, append-only terminal output for scenario plans."""

from rich import box
from rich.console import Console
from rich.table import Table
from rich.text import Text

from ..domain.motion import STEP, Action, Plan, Result

console = Console(highlight=False)
STATUS_STYLE = {"SUCCESS": "green", "FAILED": "red", "PREEMPTED": "yellow"}


def coordinates(point) -> str:
    return "(" + ", ".join(f"{value:.2f}" for value in point) + ")"


def action_target(action: Action) -> str:
    if action.invalid:
        return action.invalid
    if action.points:
        count = len(action.points)
        label = "waypoint" if count == 1 else "waypoints"
        return f"{count} {label} to {coordinates(action.points[-1])}"
    target = coordinates(action.target) if action.target is not None else ""
    return " ".join(filter(None, (action.object_id, target)))


def show_planning(reason: str | None) -> None:
    console.print()
    title = Text("Replanning" if reason else "Planning", style="bold cyan")
    if reason:
        title.append(f"  {reason.replace('_', ' ')}", style="dim")
    console.print(title)


def show_timing(total: float, solver: float | None, status: str) -> None:
    solve_time = f"{solver:.3f} s" if solver is not None else "unavailable"
    console.print(Text.assemble(
        "  ", ("Total plan time", "bold"), f"  {total:.3f} s",
        "   │   ", ("PDDL solver", "bold"), f"  {solve_time}",
    ))
    if status != "planned":
        console.print(Text(f"  {status.replace('_', ' ')}", style="yellow"))


def show_plan(plan: Plan) -> None:
    console.print()
    console.print(Text.assemble(("Plan", "bold cyan"), f"  {plan.robot}",
                                (f"  ·  {len(plan.actions)} steps  ·  {plan.plan_id[:8]}", "dim")))
    table = Table("Step", "Action", "Target", header_style="bold", box=box.SIMPLE,
                  padding=(0, 1))
    for index, action in enumerate(plan.actions, 1):
        table.add_row(str(index), Text(action.kind, style="cyan"), Text(action_target(action)))
    console.print(table)
    console.print(Text("Execution", style="bold cyan"))


def show_result(result: Result, tick: int, total: int) -> None:
    label = f"{result.action_type} {result.object_id}".rstrip()
    console.print(Text.assemble(
        (f"  {tick * STEP:6.1f} s  {result.action_index + 1:>2}/{total:<2}  ", "dim"),
        (f"{result.status:<9}", STATUS_STYLE.get(result.status, "")),
        f"  {label}", (f"  ·  {result.detail.replace('_', ' ')}", "dim"),
    ))


def show_outcome(outcome: dict, directory) -> None:
    status = outcome["scenario_outcome"]
    console.print()
    style = {"PASS": "bold green", "STOPPED": "bold yellow"}.get(status, "bold red")
    console.print(Text.assemble((status, style),
                                f"  {outcome['reason'].replace('_', ' ')}"))
    console.print(Text.assemble(("  Artifacts  ", "dim"), str(directory)), soft_wrap=True)
