from pathlib import Path

import pytest
import yaml

from spark_navigation_sim.io.scenario_schema import InputError, load_scenario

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
        "objects": {"parcel": {"x": 0.5, "y": 0.25, "z": 0.15}},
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
