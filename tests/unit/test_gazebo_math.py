from math import cos, sin
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import pytest

from spark_navigation_sim.domain.motion import Action, Plan
from spark_navigation_sim.domain.world import Obstacle, ObstacleEvent
from spark_navigation_sim.io.scenario_schema import load_world, load_yaml
from spark_navigation_sim.physics.gait import HIP_OFFSET, LOWER_LENGTH, UPPER_X, UPPER_Z, leg_angles, leg_targets
from spark_navigation_sim.physics.model import write_world
from spark_navigation_sim.physics.simulation import GazeboSimulation

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("side", [-1, 1])
def test_spot_leg_inverse_kinematics_matches_urdf_chain(side):
    foot = (0.064, side * 0.15, -0.46)
    roll, hip, knee = leg_angles(*foot, side)
    x = UPPER_X * cos(hip) - UPPER_Z * sin(hip) - LOWER_LENGTH * sin(hip + knee)
    z = -UPPER_X * sin(hip) - UPPER_Z * cos(hip) - LOWER_LENGTH * cos(hip + knee)
    y = side * HIP_OFFSET
    assert (x, y * cos(roll) - z * sin(roll), y * sin(roll) + z * cos(roll)) == pytest.approx(foot)
    assert leg_targets(0.37) == leg_targets(0.0)
    assert leg_targets(0.37, 0.13) != leg_targets(0.0, 0.13)


def test_physics_follow_requires_measured_progress_and_respects_closure():
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/task_route.yaml"))
    plan = Plan("walk", world.robot.name, (Action("FOLLOW", ((0.0, 0.0), (0.4, 0.0))),))
    sim = GazeboSimulation(world, ())
    sim.controller = SimpleNamespace(healthy=lambda: True, hold=lambda: None)
    sim.observe_base((0.0, 0.0), 0.0, 0.0)
    sim.submit(plan)
    for tick in range(15):
        sim.observe_base((0.0, 0.0), 0.0, tick * 0.1)
        sim.step()
    assert sim.results == []
    assert sim.point == (0.0, 0.0)
    assert sim.motion_goal == ((0.4, 0.0), 0.0)
    sim.observe_base((0.39, 0.02), 0.0, 1.5)
    for _ in range(5):
        sim.step()
    assert sim.results == []
    # Crossing the goal in one sample followed by drift does not finish the action.
    sim.observe_base((0.51, 0.0), 0.0, 1.6)
    sim.step()
    assert sim.motion_goal == ((0.4, 0.0), 0.0)
    for tick in range(17, 21):
        sim.observe_base((0.39, 0.02), 0.0, tick * 0.1)
        sim.step()
    assert sim.results[0].status == "SUCCESS"

    box = Obstacle((0.25, 0.0, 0.25), (0.1, 0.1, 0.5))
    closed = GazeboSimulation(world, (ObstacleEvent(4, "add_obstacle", "barrier", box),))
    closed.controller = sim.controller
    closed.observe_base((0.0, 0.0), 0.0, 0.0)
    closed.submit(plan)
    for tick in range(5):
        closed.observe_base((0.0, 0.0), 0.0, tick * 0.1)
        closed.step()
    assert closed.results[0].detail == "blocked_path"
    assert closed.motion_goal is None


def test_generated_world_has_only_floor_collision(tmp_path):
    path = tmp_path / "world.sdf"
    layout = SimpleNamespace(waypoints={"a": (500, 0), "b": (501, 0)},
                             objects={"cube": (500.63, 0.0, 0.04)})
    write_world(path, layout)
    world = ET.parse(path).getroot().find("world")
    assert world.find("model[@name='floor']/static").text == "true"
    assert world.find("model[@name='floor']/pose").text == "500.5 0.0 -0.05 0 0 0"
    assert [model.get("name") for model in world.findall("model")] == ["floor"]
    assert world.findall(".//uri") == []


def test_physics_projects_measured_poses_onto_office_elevations():
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/task_route.yaml"))
    world.elevations = {"start": 1.0, "goal": 1.2}
    sim = GazeboSimulation(world, ())
    sim.controller = SimpleNamespace(
        body_position=(0.0, 0.0, 0.53),
        body_rotation=SimpleNamespace(as_quat=lambda: (0, 0, 0, 1)),
    )
    assert sim.body_transform[0] == pytest.approx(1.53)
    sim.occupied_edge = world.edges[0]
    sim.observe_base((0.5, 0.04), 0.0, 1.0)
    assert sim.point == (0.5, 0.04)
    assert sim.body_transform[0] == pytest.approx(1.63)
    assert sim.gazebo_target((0.75, 0.3, 1.4)) == pytest.approx((0.75, 0.3, 0.3))


def test_physics_reports_a_stalled_walk():
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/task_route.yaml"))
    sim = GazeboSimulation(world, ())
    sim.controller = SimpleNamespace(healthy=lambda: True, hold=lambda: None)
    sim.submit(Plan("walk", world.robot.name, (Action("FOLLOW", ((0.0, 0.0), (1.0, 0.0))),)))
    for tick in range(130):
        sim.observe_base((0.0, 0.0), 0.0, tick * 0.1)
        sim.step()
        if sim.active is None:
            break
    assert sim.results[0].detail == "gazebo_no_forward_progress"
    assert sim.motion_goal is None


def test_physics_follow_accepts_a_measured_planner_start_next_to_its_waypoint():
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/task_route.yaml"))
    measured = (0.01, 0.03)
    plan = Plan("planned-walk", world.robot.name, (Action("FOLLOW", (measured, (0, 0), (1, 0))),))
    sim = GazeboSimulation(world, ())
    sim.controller = SimpleNamespace(healthy=lambda: True, hold=lambda: None)
    for tick in range(5):
        sim.observe_base(measured, 0.0, tick * 0.1)
        if tick == 0:
            sim.submit(plan)
        sim.step()
    assert sim.results == []
    assert sim.reached == [measured, (0, 0)]
    assert sim.motion_goal == ((1, 0), pytest.approx(-0.03, abs=0.001))


def test_physics_updates_virtual_objects_after_motion_result():
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/task_route.yaml"))
    pick = Action("PICK", object_id="parcel", robot_point=(0.0, 0.0, 0.0), target=world.objects["parcel"])
    place = Action("PLACE", object_id="parcel", robot_point=pick.robot_point, target=(0.3, 0.4, 0.15))
    plan = Plan("arm", world.robot.name, (pick, place))
    sim = GazeboSimulation(world, ())

    def start_manipulation(action):
        feedback = iter(((None, ""), ("SUCCESS", "object_picked" if action is pick else "object_placed")))
        return SimpleNamespace(advance=lambda: next(feedback))

    sim.controller = SimpleNamespace(healthy=lambda: True, start_manipulation=start_manipulation)
    sim.submit(plan)
    expected = [
        (None, {"parcel": pick.target}),
        ("parcel", {}),
        ("parcel", {}),
        (None, {"parcel": place.target}),
    ]
    for tick, state in enumerate(expected):
        sim.observe_base((0.0, 0.0), 0.0, tick * 0.1)
        sim.step()
        assert (sim.held_object, sim.objects) == state
    assert sim.active is None
    assert world.objects == {"parcel": pick.target}
