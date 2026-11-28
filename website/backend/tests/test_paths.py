import math

import pytest

import extensions
from constants.http_status import BAD_REQUEST_CODE, MISSION_REFUSED_CODE, OK_CODE
from constants.path_planning import CANDIDATE_COUNT, OTHER_ROBOT_RADIUS_M, ROBOT_RADIUS_M
from constants.trajectory import MAX_WAYPOINTS
from path_planner import PathPlanner, PlanningError

RESOLUTION = 0.05
SIZE = 240
BLOCK = (4.5, 7.5)


def room(block=True):
    data = []
    for row in range(SIZE):
        for col in range(SIZE):
            x, y = col * RESOLUTION, row * RESOLUTION
            wall = x < 0.3 or x > 11.7 or y < 0.3 or y > 11.7
            inside = block and BLOCK[0] < x < BLOCK[1] and BLOCK[0] < y < BLOCK[1]
            data.append(100 if wall or inside else 0)
    return {"info": {"width": SIZE, "height": SIZE, "resolution": RESOLUTION,
                     "origin": {"position": {"x": 0.0, "y": 0.0}}}, "data": data}


@pytest.fixture
def planner(monkeypatch):
    planner = PathPlanner()
    planner.update_map(room())
    monkeypatch.setattr(extensions, "path_planner", planner)
    monkeypatch.setattr("api_routes.path_planner", planner)
    return planner


def clear_of_walls(point):
    x, y = point["x"], point["y"]
    in_block = BLOCK[0] - ROBOT_RADIUS_M < x < BLOCK[1] + ROBOT_RADIUS_M and \
        BLOCK[0] - ROBOT_RADIUS_M < y < BLOCK[1] + ROBOT_RADIUS_M
    return not in_block and 0.3 + ROBOT_RADIUS_M - 0.1 <= x <= 11.7 - ROBOT_RADIUS_M + 0.1


def test_three_paths_link_the_robot_to_the_destination_around_the_obstacle(planner):
    paths = planner.candidates((2.0, 6.0), (10.0, 6.0))

    assert len(paths) == CANDIDATE_COUNT
    for path in paths:
        assert path["waypoints"][-1] == {"x": 10.0, "y": 6.0}
        assert 0 < len(path["waypoints"]) <= MAX_WAYPOINTS
        assert all(clear_of_walls(point) for point in path["waypoints"])


def test_the_paths_go_round_the_obstacle_on_both_sides(planner):
    paths = planner.candidates((2.0, 6.0), (10.0, 6.0))

    sides = {"above" if max(point["y"] for point in path["waypoints"]) > BLOCK[1] else "below"
             for path in paths}
    assert sides == {"above", "below"}


def test_the_paths_differ_even_without_an_obstacle_between(planner):
    planner.update_map(room(block=False))

    paths = planner.candidates((2.0, 6.0), (10.0, 6.0))

    middles = [path["waypoints"][len(path["waypoints"]) // 2]["y"] for path in paths]
    assert len(paths) == CANDIDATE_COUNT
    assert max(middles) - min(middles) > 0.5


def dead_end():
    data = []
    for row in range(SIZE):
        for col in range(SIZE):
            x, y = col * RESOLUTION, row * RESOLUTION
            data.append(0 if 1.0 < x < 9.0 and 5.4 < y < 6.6 else 100)
    return {"info": {"width": SIZE, "height": SIZE, "resolution": RESOLUTION,
                     "origin": {"position": {"x": 0.0, "y": 0.0}}}, "data": data}


def test_three_paths_are_offered_even_in_a_dead_end_corridor(planner):
    planner.update_map(dead_end())

    paths = planner.candidates((2.0, 6.0), (8.0, 6.0))

    assert [path["id"] for path in paths] == ["path-1", "path-2", "path-3"]
    assert all(path["waypoints"][-1] == {"x": 8.0, "y": 6.0} for path in paths)


def test_a_placed_obstacle_is_avoided(planner):
    planner.update_map(room(block=False))
    obstacle = {"x": 6.0, "y": 6.0, "size": 2.0, "shape": "box"}

    paths = planner.candidates((2.0, 6.0), (10.0, 6.0), [obstacle])

    for path in paths:
        assert all(abs(point["x"] - 6.0) > 1.0 or abs(point["y"] - 6.0) > 1.0 for point in path["waypoints"])


def test_a_destination_inside_an_obstacle_is_refused(planner):
    with pytest.raises(PlanningError):
        planner.candidates((2.0, 6.0), (6.0, 6.0))


def test_there_is_no_path_without_a_map():
    with pytest.raises(PlanningError):
        PathPlanner().candidates((2.0, 6.0), (10.0, 6.0))


def test_the_route_answers_the_candidate_paths(client, planner, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "position", lambda robot_id: {"x": 2.0, "y": 6.0, "yaw": 0.0})

    response = client.get("/api/robots/go2_1/paths?x=10&y=6")

    assert response.status_code == OK_CODE
    body = response.get_json()
    assert body["destination"] == {"x": 10.0, "y": 6.0}
    assert [path["id"] for path in body["paths"]] == ["path-1", "path-2", "path-3"]


def test_the_route_keeps_the_paths_away_from_the_other_robot(client, planner, monkeypatch):
    planner.update_map(room(block=False))
    monkeypatch.setattr(extensions.robot_client, "position", lambda robot_id: {"x": 2.0, "y": 6.0, "yaw": 0.0})
    monkeypatch.setattr(extensions.robot_client, "positions", lambda: [
        {"id": "go2_1", "x": 2.0, "y": 6.0, "yaw": 0.0},
        {"id": "go2_2", "x": 6.0, "y": 6.0, "yaw": 0.0},
    ])

    paths = client.get("/api/robots/go2_1/paths?x=10&y=6").get_json()["paths"]

    clearance = OTHER_ROBOT_RADIUS_M + ROBOT_RADIUS_M - 0.1
    assert len(paths) == CANDIDATE_COUNT
    for path in paths:
        assert all(math.hypot(point["x"] - 6.0, point["y"] - 6.0) > clearance for point in path["waypoints"])


@pytest.mark.parametrize("query", ["", "?x=1", "?x=a&y=1", "?x=nan&y=1"])
def test_the_route_refuses_a_bad_destination(client, planner, query):
    assert client.get(f"/api/robots/go2_1/paths{query}").status_code == BAD_REQUEST_CODE


def test_the_route_refuses_a_robot_without_position(client, planner, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "position", lambda robot_id: None)

    assert client.get("/api/robots/go2_1/paths?x=10&y=6").status_code == MISSION_REFUSED_CODE


def test_the_route_refuses_an_unknown_robot(client, planner):
    assert client.get("/api/robots/go2_9/paths?x=10&y=6").status_code == MISSION_REFUSED_CODE


ZONE = {"min": {"x": 0.5, "y": 4.0}, "max": {"x": 11.5, "y": 11.5}}


def test_the_paths_stay_inside_the_safety_zone(planner):
    paths = planner.candidates((2.0, 6.0), (10.0, 6.0), zone=ZONE)

    margin = ROBOT_RADIUS_M - 0.1
    assert len(paths) == CANDIDATE_COUNT
    for path in paths:
        assert all(ZONE["min"]["y"] + margin <= point["y"] <= ZONE["max"]["y"] - margin
                   and ZONE["min"]["x"] + margin <= point["x"] <= ZONE["max"]["x"] - margin
                   for point in path["waypoints"])
        assert max(point["y"] for point in path["waypoints"]) > BLOCK[1]


def test_a_destination_outside_the_safety_zone_is_refused(planner):
    with pytest.raises(PlanningError, match="zone de sécurité"):
        planner.candidates((2.0, 6.0), (10.0, 2.0), zone=ZONE)


def test_the_route_keeps_the_paths_inside_the_fleet_safety_zone(client, planner, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "position", lambda robot_id: {"x": 2.0, "y": 6.0, "yaw": 0.0})
    monkeypatch.setattr(extensions.geofence, "_zone", ZONE)

    response = client.get("/api/robots/go2_1/paths?x=10&y=2")

    assert response.status_code == MISSION_REFUSED_CODE
    assert "zone de sécurité" in response.get_json()["message"]
