from pathlib import Path

import pytest

from spark_navigation_sim.io.scenario_draft import ScenarioDraft, parse_clauses, validate_clauses
from spark_navigation_sim.io.scenario_schema import InputError, load_scenario

ROOT = Path(__file__).resolve().parents[2]
SCRIPTED = ROOT / "tests/fixtures/scenarios/static_follow.yaml"
OFFICE = ROOT / "data/scenes/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json"


def test_open_edit_save_and_reopen_scripted_scenario(tmp_path):
    draft = ScenarioDraft(scenario=SCRIPTED)
    original = load_scenario(SCRIPTED)
    assert draft.clauses is None
    assert draft.data["dsg"] == str(original.graph_path)
    assert draft.data["actions"] == original.data["actions"]
    assert draft.data["world"] == original.data["world"]

    draft.data["scenario_id"] = "edited_copy"
    draft.set_pose(0.5, 0, 1.2)
    obstacle = {
        "tick": 5, "type": "add_obstacle", "obstacle_id": "box",
        "center": {"x": 1, "y": 0.5, "z": 0.25},
        "size": {"x": 0.3, "y": 0.3, "z": 0.5},
    }
    draft.set_events([{"tick": 8, "type": "remove_obstacle", "obstacle_id": "box"}, obstacle])
    assert not draft.preview(4).blocked
    assert draft.preview(5).blocked == {("b", "c")}
    assert not draft.preview(8).blocked
    target = draft.export(tmp_path)
    reopened = ScenarioDraft(scenario=target)
    assert reopened.data == load_scenario(target).data
    assert reopened.data["initial_state"]["robot_pose"] == {"x": 0.5, "y": 0, "yaw": 1.2}
    assert reopened.data["expected"] == original.data["expected"]
    assert len(reopened.data["events"]) == 2

    reopened.set_pose(0, 0, 0.3)
    reopened.reset()
    assert reopened.data["initial_state"]["robot_pose"]["yaw"] == 1.2

    reopened.set_pose(0.1, 0.1, 0.3, snap=True)
    with pytest.raises(InputError, match="already exists"):
        reopened.export(tmp_path)
    assert reopened.export(tmp_path, overwrite=True) == target
    assert load_scenario(target).world.robot.initial == (0.0, 0.0)
    assert load_scenario(SCRIPTED).world.robot.yaw == original.world.robot.yaw
    with target.open("a", encoding="utf-8") as stream:
        stream.write("# edited externally\n")
    with pytest.raises(InputError, match="changed since it was opened"):
        reopened.export(tmp_path, overwrite=True)
    assert target.read_text().endswith("# edited externally\n")


def test_goal_parser_preserves_distinct_negation_semantics():
    clauses = parse_clauses("""(and (at-place p1)
        (not (visited-place p2)) ; bypass the side aisle
        (not (object-in-place o158 p2)) (object-in-place o158 p1))""")
    symbols = {"place": {"p1", "p2"}, "object": {"o158"}, "region": {"r3"}}
    assert validate_clauses(clauses, symbols) == {"o158": "p1"}
    with pytest.raises(InputError, match="one positive robot finish"):
        validate_clauses([*clauses, "(in-region r3)"], symbols)
    with pytest.raises(InputError, match="Conflicting requirements"):
        validate_clauses([*clauses, "(visited-place p2)"], symbols)
    with pytest.raises(InputError, match="not a selectable object"):
        validate_clauses(["(holding p1)"], symbols)
    assert parse_clauses("(or (at-place p1) (at-place p2))") is None


def test_office_draft_rejects_a_route_goal_excluded_by_the_same_mission():
    draft = ScenarioDraft(dsg=OFFICE)
    start = draft.data["initial_state"]["robot_pose"]
    assert draft.world.adjacent_segment((start["x"], start["y"]), (start["x"], start["y"])) is not None
    draft.set_pose(*draft.places["p194613"][:2], 0)
    clauses = ["(at-place p189060)", "(not (visited-place p189060))"]
    with pytest.raises(InputError, match="is unreachable"):
        draft.validate_goal(clauses)
    draft.set_clauses(["(at-place p189060)"])
    draft.validate()
