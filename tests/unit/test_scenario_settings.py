from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from spark_navigation_sim.io import graph_io
from spark_navigation_sim.io.scenario_schema import (
    InputError,
    load_scenario,
    normalize_initial_state,
    resolve_object_interaction_flags,
)

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def scenario_file(tmp_path):
    path = tmp_path / "scenario.yaml"
    data = {
        "schema_version": 1, "scenario_id": "settings", "max_duration_s": 10,
        "world": str(ROOT / "tests/fixtures/worlds/task_route.yaml"),
        "actions": str(ROOT / "tests/fixtures/actions/inspect_and_move.yaml"),
        "dsg": str(ROOT / "tests/fixtures/scenes/scene_graph.json"),
        "initial_state": {"robot_pose": {"x": 0, "y": 0, "yaw": 0}},
    }
    return path, data


def test_settings_and_initial_state_are_resolved_per_run(scenario_file):
    path, data = scenario_file
    data["simulator"] = "physics"
    data["initial_state"] = {
        "robot_pose": {"x": 0.3, "y": 0, "yaw": 1},
        "object_positions": {"parcel": {"x": 0.5, "y": 0.25, "z": 0.15}},
    }
    path.write_text(yaml.safe_dump(data))
    scenario = load_scenario(path, simulator="minimalist", visualization="rviz")
    assert scenario.settings.simulator == "minimalist"
    assert scenario.settings.visualization == "rviz"
    assert scenario.world.robot.initial == (0.3, 0)
    assert scenario.world.robot.yaw == 1
    assert scenario.world.objects["parcel"] == (0.5, 0.25, 0.15)
    assert load_scenario(path).settings.simulator == "physics"


def test_rviz_defaults_and_headless_overrides(scenario_file):
    path, data = scenario_file
    path.write_text(yaml.safe_dump(data))
    assert load_scenario(path).settings.visualization == "rviz"
    assert load_scenario(path, visualization="none").settings.visualization == "none"

    path.write_text(yaml.safe_dump({**data, "visualization": "none"}))
    assert load_scenario(path).settings.visualization == "none"
    assert load_scenario(path, visualization="rviz").settings.visualization == "rviz"


@pytest.mark.parametrize(("override", "error"), [
    ({"mode": "planner"}, "unexpected fields.*mode"),
    ({"visualization": 1}, "visualization"),
    ({"simulator": False}, "simulator"),
    ({"pddl_goal": "(visited-place p2)"}, "exactly one of actions or pddl_goal"),
    ({"generate_world": True}, "exactly one of world or generate_world"),
    ({"manipulation_graph": "write_back"}, "manipulation_graph requires a PDDL scenario"),
    ({"initial_state": {"robot_pose": {"x": 0, "y": 0, "yaw": 0}, "object_interaction_flags": []}},
     "object_interaction_flags requires a PDDL scenario"),
])
def test_incompatible_settings_are_rejected(scenario_file, override, error):
    path, data = scenario_file
    path.write_text(yaml.safe_dump({**data, **override}))
    with pytest.raises(InputError, match=error):
        load_scenario(path)


def test_authored_world_still_requires_a_dsg(scenario_file):
    path, data = scenario_file
    del data["dsg"]
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(InputError, match="missing fields.*dsg"):
        load_scenario(path)


def test_world_pose_cannot_substitute_for_scenario_initial_state(scenario_file):
    path, data = scenario_file
    data["initial_state"] = {}
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(InputError, match="missing fields.*robot_pose"):
        load_scenario(path)


def test_legacy_initial_state_is_normalized():
    pose = {"x": 0, "y": 0, "yaw": 0}
    positions = {"o580": {"x": 1, "y": 0, "z": 0.5}}
    flags = {"suspicious": True}
    legacy = {"robot_pose": pose, "objects": positions, "object_planning": {"o580": flags}}
    assert normalize_initial_state(legacy) == {
        "robot_pose": pose,
        "object_positions": positions,
        "object_interaction_flags": [{"type": "symbol", "match": "o580", "flags": flags}],
    }


@pytest.mark.parametrize(("old", "new", "value"), [
    ("objects", "object_positions", {}),
    ("object_planning", "object_interaction_flags", []),
])
def test_legacy_and_current_names_cannot_be_combined(old, new, value):
    with pytest.raises(InputError, match=f"use either {new} or {old}"):
        normalize_initial_state({"robot_pose": {"x": 0, "y": 0, "yaw": 0}, old: {}, new: value})


@pytest.fixture
def object_graph():
    nodes = [
        SimpleNamespace(
            id=SimpleNamespace(str=lambda literal, name=name: name),
            attributes=SimpleNamespace(semantic_label=label),
        )
        for name, label in (("O580", 14), ("O581", 14), ("O121", 19))
    ]
    return SimpleNamespace(
        has_layer=lambda name: name == "OBJECTS",
        get_layer=lambda name: SimpleNamespace(nodes=nodes),
        get_labelspace=lambda name: SimpleNamespace(labels_to_names={14: "door", 19: "chair", 15: "table"}),
    )


def test_symbol_rule_overrides_each_explicit_flag_independent_of_order(object_graph):
    rules = [
        {"type": "symbol", "match": "o580", "flags": {"suspicious": False}},
        {"type": "label", "match": "door", "flags": {"suspicious": True, "manipulable": False}},
        {"type": "label", "match": "table", "flags": {"manipulable": False}},
    ]
    assert resolve_object_interaction_flags(rules, object_graph) == {
        "o580": {"suspicious": False, "manipulable": False},
        "o581": {"suspicious": True, "manipulable": False},
    }


@pytest.mark.parametrize(("rules", "error"), [
    ({}, "expected a list"),
    ([{"type": "class", "match": "door", "flags": {}}], "expected one of symbol, label"),
    ([{"type": "label", "match": 14, "flags": {}}], "expected a nonempty string"),
    ([{"type": "label", "match": "window", "flags": {}}], "absent from the DSG OBJECTS label space"),
    ([{"type": "symbol", "match": "o999", "flags": {}}], "absent from the DSG OBJECTS layer"),
    ([{"type": "label", "match": "door", "flags": {"suspicious": "true"}}], "expected a boolean"),
    ([{"type": "label", "match": "door", "flags": {"unknown": True}}], "unexpected fields.*unknown"),
    ([{"type": "label", "match": "door", "flags": {}}] * 2, "duplicate label rule"),
    ([{"type": "symbol", "match": "o580", "flags": {}}] * 2, "duplicate symbol rule"),
])
def test_invalid_object_interaction_flags_are_rejected(object_graph, rules, error):
    with pytest.raises(InputError, match=error):
        resolve_object_interaction_flags(rules, object_graph)


def test_chat_scenario_validates_label_rules(scenario_file, object_graph, monkeypatch):
    path, data = scenario_file
    monkeypatch.setattr(graph_io, "load_snapshot", lambda path: (object_graph, "checksum"))
    monkeypatch.setattr(graph_io, "validate_world_binding", lambda graph, world, layer: None)
    rules = [{"type": "label", "match": "door", "flags": {"suspicious": True}}]
    data["initial_state"]["object_interaction_flags"] = rules
    path.write_text(yaml.safe_dump(data))
    assert load_scenario(path, chat=True).data["initial_state"]["object_interaction_flags"] == rules

    rules[0]["match"] = "window"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(InputError, match="absent from the DSG OBJECTS label space"):
        load_scenario(path, chat=True)
