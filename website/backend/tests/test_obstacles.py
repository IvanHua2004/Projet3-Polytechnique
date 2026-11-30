import pytest

import extensions
from constants.http_status import (
    BAD_REQUEST_CODE,
    MISSION_REFUSED_CODE,
    OK_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from robot_client import RobotUnavailable

BOX = {"shape": "box", "color": "#3b82f6", "size": 0.8, "height": 1.2, "x": 2.0, "y": -1.5}


@pytest.fixture(autouse=True)
def no_obstacles():
    extensions.obstacles.clear()
    yield
    extensions.obstacles.clear()


def spawned(**request):
    return {"success": True, "message": "spawned obstacle_1", "name": "obstacle_1",
            "x": request["x"], "y": request["y"]}


def test_an_obstacle_is_dropped_at_the_point_clicked_and_listed(client, monkeypatch):
    calls = []

    def spawn_obstacle(**request):
        calls.append(request)
        return spawned(**request)

    monkeypatch.setattr(extensions.robot_client, "spawn_obstacle", spawn_obstacle)

    response = client.post("/api/obstacles", json={**BOX, "force": True})

    assert response.status_code == OK_CODE, response.get_json()
    assert calls == [{**BOX, "force": True}]
    assert response.get_json()["obstacle"] == {**BOX, "name": "obstacle_1"}
    assert client.get("/api/obstacles").get_json() == {"obstacles": [{**BOX, "name": "obstacle_1"}]}


def test_the_defaults_fill_what_the_request_leaves_out(client, monkeypatch):
    calls = []
    monkeypatch.setattr(extensions.robot_client, "spawn_obstacle",
                        lambda **request: calls.append(request) or spawned(**request))

    client.post("/api/obstacles", json={"x": 1, "y": 2})

    assert calls == [{"shape": "box", "color": "#e6661a", "size": 0.5, "height": 1.0,
                      "x": 1.0, "y": 2.0, "force": False}]


def test_a_refused_drop_answers_409_with_the_bridges_reason_and_is_not_listed(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "spawn_obstacle", lambda **_: {
        "success": False, "message": "refused at (4.90, 0.00): against wall_east", "name": "", "x": 0.0, "y": 0.0})

    response = client.post("/api/obstacles", json=BOX)

    assert response.status_code == MISSION_REFUSED_CODE
    assert "wall_east" in response.get_json()["message"]
    assert client.get("/api/obstacles").get_json() == {"obstacles": []}


@pytest.mark.parametrize("change", [
    {"shape": "sphere"},
    {"color": "blue"},
    {"size": 0.05},
    {"height": 5.0},
    {"x": "left"},
    {"y": True},
])
def test_a_bad_request_is_refused_before_reaching_the_robot(client, monkeypatch, change):
    def spawn_obstacle(**_):
        raise AssertionError("the bridge must not be called")

    monkeypatch.setattr(extensions.robot_client, "spawn_obstacle", spawn_obstacle)

    response = client.post("/api/obstacles", json={**BOX, **change})

    assert response.status_code == BAD_REQUEST_CODE, change


def test_without_rosbridge_a_drop_answers_503(client, monkeypatch):
    def spawn_obstacle(**_):
        raise RobotUnavailable("Robots' rosbridge not reachable")

    monkeypatch.setattr(extensions.robot_client, "spawn_obstacle", spawn_obstacle)

    assert client.post("/api/obstacles", json=BOX).status_code == ROBOT_UNAVAILABLE_CODE


def test_one_obstacle_or_all_of_them_are_removed(client, monkeypatch):
    removed = []
    monkeypatch.setattr(extensions.robot_client, "remove_obstacle",
                        lambda name="": removed.append(name) or (True, "removed"))
    extensions.obstacles["obstacle_1"] = {**BOX, "name": "obstacle_1"}
    extensions.obstacles["obstacle_2"] = {**BOX, "name": "obstacle_2"}

    assert client.delete("/api/obstacles/obstacle_1").status_code == OK_CODE
    assert [o["name"] for o in client.get("/api/obstacles").get_json()["obstacles"]] == ["obstacle_2"]
    assert client.delete("/api/obstacles").status_code == OK_CODE
    assert client.get("/api/obstacles").get_json() == {"obstacles": []}
    assert removed == ["obstacle_1", ""]


def test_a_removal_the_bridge_refuses_answers_409_and_keeps_the_obstacle(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "remove_obstacle",
                        lambda name="": (False, f"no obstacle named {name} was spawned here"))
    extensions.obstacles["obstacle_1"] = {**BOX, "name": "obstacle_1"}

    assert client.delete("/api/obstacles/obstacle_1").status_code == MISSION_REFUSED_CODE
    assert len(client.get("/api/obstacles").get_json()["obstacles"]) == 1


def test_a_model_is_placed_and_listed_with_the_footprint_the_planner_avoids(client, monkeypatch):
    calls = []
    monkeypatch.setattr(extensions.robot_client, "spawn_obstacle",
                        lambda **request: calls.append(request) or spawned(**request))

    response = client.post("/api/obstacles", json={"model": "construction_cone", "x": 1, "y": -2})

    assert response.status_code == OK_CODE, response.get_json()
    assert calls[0]["model"] == "construction_cone"
    placed = response.get_json()["obstacle"]
    assert placed["model"] == "construction_cone"
    assert placed["shape"] == "cylinder"
    assert placed["size"] == pytest.approx(0.5)


@pytest.mark.parametrize("body", [
    {"model": "ground_plane", "x": 1, "y": 2},
    {"model": "../models/construction_cone", "x": 1, "y": 2},
    {"model": [], "x": 1, "y": 2},
    {"model": "construction_cone", "x": "left", "y": 2},
])
def test_a_model_that_is_not_on_the_list_is_refused_before_reaching_the_robot(client, monkeypatch, body):
    def spawn_obstacle(**_):
        raise AssertionError("the bridge must not be called")

    monkeypatch.setattr(extensions.robot_client, "spawn_obstacle", spawn_obstacle)

    assert client.post("/api/obstacles", json=body).status_code == BAD_REQUEST_CODE
