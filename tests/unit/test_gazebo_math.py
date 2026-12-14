from dataclasses import replace
from math import cos, dist, sin
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import pytest

from spark_navigation_sim.domain.motion import Action, Plan
from spark_navigation_sim.domain.world import Obstacle, ObstacleEvent
from spark_navigation_sim.io.graph_io import read_snapshot_json
from spark_navigation_sim.io.scenario_schema import InputError, load_scenario, load_world, load_yaml
from spark_navigation_sim.physics.gait import HIP_OFFSET, LOWER_LENGTH, UPPER_X, UPPER_Z, leg_angles
from spark_navigation_sim.physics.model import write_world
from spark_navigation_sim.physics.simulation import GazeboSimulation
from spark_navigation_sim.domain.spline import bspline_path, interpolate, rounded_turn
from spark_navigation_sim.physics.limits import PhysicsLimits, load_physics_limits

ROOT = Path(__file__).resolve().parents[2]


def test_physics_limits_load_override_and_respect_world_ceiling(tmp_path):
    config = tmp_path / "spot.yaml"
    config.write_text("max_linear_speed_mps: 0.25\nmax_angular_speed_radps: 1.5\n")
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/spline_loop.yaml"))
    sim = GazeboSimulation(world, (), speed_limits=load_physics_limits(config))
    assert GazeboSimulation(world, ()).speed_limits == load_physics_limits().capped_by(world.robot)
    assert sim.speed_limits == PhysicsLimits(0.25, 1.0)
    assert (world.robot.linear_speed, world.robot.angular_speed) == (0.5, 1.0)

    straight = rounded_turn((0, 0), (1, 0), (2, 0), 1.0, 0.20)
    assert straight.command(straight.entry, sim.speed_limits)[2] == 0.25

    config.write_text("max_linear_speed_mps: 0\nmax_angular_speed_radps: .nan\n")
    with pytest.raises(InputError, match="max_linear_speed_mps"):
        load_physics_limits(config)


@pytest.mark.parametrize("side", [-1, 1])
def test_spot_leg_inverse_kinematics_matches_urdf_chain(side):
    foot = (0.064, side * 0.15, -0.46)
    roll, hip, knee = leg_angles(*foot, side)
    x = UPPER_X * cos(hip) - UPPER_Z * sin(hip) - LOWER_LENGTH * sin(hip + knee)
    z = -UPPER_X * sin(hip) - UPPER_Z * cos(hip) - LOWER_LENGTH * cos(hip + knee)
    y = side * HIP_OFFSET
    assert (x, y * cos(roll) - z * sin(roll), y * sin(roll) + z * cos(roll)) == pytest.approx(foot)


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


def test_physics_held_object_tracks_gripper_and_release_pose():
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/task_route.yaml"))
    sim = GazeboSimulation(world, ())
    sim.map_floor_z = 1.0
    sim.controller = SimpleNamespace(healthy=lambda: True, grasp_point=lambda: (0.7, 0.1, 0.79))
    assert sim.held_object_position == pytest.approx((0.7, 0.1, 1.79))
    sim.manipulation = SimpleNamespace(released=True, target=(0.6, 0.2, 0.25))
    assert sim.held_object_position == pytest.approx((0.6, 0.2, 1.25))
    sim.controller.body_crouch_target = 0.04
    sim._reset_action()
    assert sim.controller.body_crouch_target == 0.0


def test_physics_cancels_manipulation_after_controller_teardown():
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/task_route.yaml"))
    sim = GazeboSimulation(world, ())
    action = Action("PICK", object_id="parcel", robot_point=(0.0, 0.0, 0.0), target=world.objects["parcel"])
    sim.submit(Plan("pick", world.robot.name, (action,)))
    sim.manipulation = object()

    sim.cancel("simulation_stopped")

    assert sim.manipulation is None
    assert sim.results[0].status == "PREEMPTED"
    assert sim.results[0].detail == "simulation_stopped"


def test_spline_settings_are_opt_in_and_bounded():
    path = ROOT / "scenarios/validation/spline_loop.yaml"
    assert load_scenario(path, simulator="physics").settings.path_follower == "waypoint"
    for strength in (0, 0.3, 1):
        config = load_scenario(path, simulator="physics", path_follower="bezier", smoothness=strength)
        assert config.settings.smoothness == strength
        assert config.world.certified_clearance_radius == 0.55
    for strength in (-0.1, 1.1, float("nan")):
        with pytest.raises(InputError, match="smoothness"):
            load_scenario(path, simulator="physics", path_follower="bezier", smoothness=strength)
    minimalist = load_scenario(path, path_follower="bezier")
    assert minimalist.settings.smoothness == 0.5
    assert minimalist.data["path_follower"] == "bezier"
    with pytest.raises(InputError, match="expected one of waypoint, bezier, bspline"):
        load_scenario(path, simulator="physics", path_follower="spline")


def test_spline_loop_scene_matches_world():
    scenario = load_scenario(ROOT / "scenarios/validation/spline_loop.yaml")
    graph, _ = read_snapshot_json(scenario.graph_path)
    positions = {node["id"]: tuple(node["attributes"]["position"]) for node in graph["nodes"]}
    bindings = {key: int(node["dsg_node"])
                for key, node in scenario.world_data["navigation"]["waypoints"].items()}
    assert positions == {bindings[key]: (*xy, scenario.world.elevation(xy))
                         for key, xy in scenario.world.waypoints.items()}
    assert {frozenset((edge["source"], edge["target"])) for edge in graph["edges"]} == {
        frozenset((bindings[a], bindings[b])) for a, b in scenario.world.edges
    }


def test_office_bezier_respects_the_generated_centerline_clearance():
    scenario = load_scenario(ROOT / "scenarios/validation/corridor_checkpoints.yaml")
    certified = GazeboSimulation(scenario.world, (), smoothness=1)
    idealized = GazeboSimulation(replace(scenario.world, certified_clearance_radius=None), (), smoothness=1)
    for action in scenario.plan.actions:
        assert [point[:2] for point in certified.follow_path(action)] == list(action.points)
        path = idealized.follow_path(action)
        assert len(path) > len(action.points)
        assert path[0][:2] == action.points[0]
        assert path[-1][:2] == action.points[-1]
        assert len({z for _, _, z in path}) > 1


def test_bezier_strength_moves_only_inner_controls():
    a, b, c = (0, 0), (1, 0), (1, 1)
    light = rounded_turn(a, b, c, 0.3, 0.3)
    strong = rounded_turn(a, b, c, 1.0, 0.3)
    assert light.entry == strong.entry == (0.5, 0)
    assert light.exit == strong.exit == (1, 0.5)
    assert strong.point(0.5)[1] > light.point(0.5)[1]
    bounded = rounded_turn(a, b, c, 1.0, 0.15)
    assert bounded.point(0.5)[1] < strong.point(0.5)[1]
    assert rounded_turn(a, b, c, 1.0, 0.05) is None


def test_bspline_fits_multiple_waypoints_with_fixed_action_endpoints():
    points = ((0, 0), (1, 0), (2, 0), (2, 1), (2, 2))
    light, _ = bspline_path(points, 0.3, 0.25)
    strong, _ = bspline_path(points, 1.0, 0.25)
    assert strong.entry == light.entry == points[0]
    assert strong.exit == light.exit == points[-1]
    assert strong.point(0.5) != pytest.approx(light.point(0.5))
    assert bspline_path(points[:3], 1.0, 0.25) is None


@pytest.mark.parametrize("close_outgoing", (False, True))
@pytest.mark.parametrize("certified", (False, True))
def test_physics_bspline_follows_the_loop_without_skipping_to_its_end(close_outgoing, certified):
    scenario = load_scenario(ROOT / "scenarios/validation/spline_loop.yaml")
    if not certified:
        scenario.world.certified_clearance_radius = None
        scenario.world.elevations["b"] = 0.02
    sim = GazeboSimulation(scenario.world, (), smoothness=1, path_follower="bspline")
    sim.controller = SimpleNamespace(healthy=lambda: True, hold=lambda: None)
    action = scenario.plan.actions[0]
    assert len(sim.follow_path(action)) > len(action.points)
    sim.submit(scenario.plan)
    measured = sim.point
    for tick in range(1200):
        sim.observe_base(measured, 0.0, tick * 0.1)
        sim.step()
        if sim.active is None:
            break
        if close_outgoing and sim.bspline is not None:
            sim.world.apply(ObstacleEvent(tick, "add_obstacle", "barrier", Obstacle((2, 1, 0), (0.1,) * 3)))
        if sim.motion_goal is not None:
            target = sim.motion_goal[0]
            remaining = dist(measured, target)
            measured = interpolate(measured, target, min(1.0, 0.013 / remaining)) if remaining else target
    if close_outgoing:
        assert sim.results[0].detail == "blocked_path"
        assert sim.motion_goal is None
    else:
        assert sim.results[0].reached == action.points
        assert sim.spline_turns_completed == 1
        assert sim.distance > 6.0


@pytest.mark.parametrize("close_outgoing", (False, True))
def test_physics_spline_tracks_measured_pose_and_stops_for_closure(close_outgoing):
    world = load_world(load_yaml(ROOT / "tests/fixtures/worlds/spline_loop.yaml"))
    points = ((0, 0), (2, 0), (2, 2))
    sim = GazeboSimulation(world, (), smoothness=1)
    sim.controller = SimpleNamespace(healthy=lambda: True, hold=lambda: None)
    action = Action("FOLLOW", points)
    preview = sim.follow_path(action)
    assert preview[0] == (0, 0, 0) and preview[-1] == (2, 2, 0)
    assert (2, 0, 0) not in preview
    assert GazeboSimulation(world, ()).follow_path(action) == [(*xy, 0) for xy in points]
    sim.submit(Plan("curve", world.robot.name, (action,)))
    measured = points[0]
    for tick in range(650):
        sim.observe_base(measured, 0.0, tick * 0.1)
        sim.step()
        if sim.active is None:
            break
        if sim.turn is not None:
            displayed = sim.follow_path(action, current=True)
            assert displayed[0][:2] == measured
            assert displayed[1:-1] == preview[-len(displayed[1:]): -1]
        if close_outgoing and sim.turn is not None:
            sim.world.apply(ObstacleEvent(tick, "add_obstacle", "barrier", Obstacle((2, 1, 0), (0.1,) * 3)))
        if sim.motion_goal is not None:
            target = sim.motion_goal[0]
            delta = dist(measured, target)
            measured = interpolate(measured, target, min(1.0, 0.013 / delta)) if delta else target
    if close_outgoing:
        assert sim.results[0].detail == "blocked_path"
        assert sim.results[0].reached == points[:1]
        assert sim.motion_goal is None
    else:
        assert sim.spline_turns_completed == 1
        assert sim.results[0].reached == points
        assert sim.results[0].status == "SUCCESS"
