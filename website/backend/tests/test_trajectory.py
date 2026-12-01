import pytest

import extensions
from constants.http_status import (
    BAD_REQUEST_CODE,
    MISSION_REFUSED_CODE,
    OK_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import MissionKind
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from constants.trajectory import MAX_WAYPOINTS, TrajectoryMode, TrajectoryStatus
from main import app
from robot_client import RobotClient, RobotUnavailable
from socket_events import emit_state_update, emit_trajectory_update

WAYPOINTS = [{"x": 1.0, "y": 2.0}, {"x": -0.5, "y": 3.25}]


def test_a_trajectory_is_sent_to_the_selected_robot(client, monkeypatch):
    calls = []
    monkeypatch.setattr(
        extensions.robot_client, "follow_trajectory",
        lambda robot_id, waypoints, mode: calls.append((robot_id, waypoints, mode)) or (True, "Following"))

    response = client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})

    assert response.status_code == OK_CODE
    assert response.get_json() == {"id": "go2_1", "accepted": True, "message": "Following"}
    assert calls == [("go2_1", WAYPOINTS, TrajectoryMode.WAYPOINTS)]


@pytest.mark.parametrize("body", [
    {},
    {"waypoints": []},
    {"waypoints": [{"x": 1.0}]},
    {"waypoints": [{"x": "a", "y": 1.0}]},
    {"waypoints": [{"x": True, "y": 1.0}]},
    {"waypoints": [{"x": "1.0", "y": 1.0}]},
    {"waypoints": {"x": 1.0, "y": 1.0}},
    [],
    {"waypoints": [{"x": 0.0, "y": 0.0}] * (MAX_WAYPOINTS + 1)},
])
def test_a_bad_trajectory_is_refused_before_reaching_the_robot(client, monkeypatch, body):
    def follow_trajectory(*_):
        raise AssertionError("the robot must not be called")

    monkeypatch.setattr(extensions.robot_client, "follow_trajectory", follow_trajectory)

    assert client.post("/api/robots/go2_1/trajectory", json=body).status_code == BAD_REQUEST_CODE


def test_a_refused_trajectory_answers_409_with_the_robots_reason(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "follow_trajectory", lambda *_: (False, "The robot is busy"))

    response = client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})

    assert response.status_code == MISSION_REFUSED_CODE
    assert response.get_json()["message"] == "The robot is busy"


def test_an_unknown_robot_is_refused(client):
    response = client.post("/api/robots/go2_9/trajectory", json={"waypoints": WAYPOINTS})

    assert response.status_code == MISSION_REFUSED_CODE


def test_an_unreachable_robot_answers_503(client, monkeypatch):
    def follow_trajectory(*_):
        raise RobotUnavailable("down")

    monkeypatch.setattr(extensions.robot_client, "follow_trajectory", follow_trajectory)

    response = client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})

    assert response.status_code == ROBOT_UNAVAILABLE_CODE


def test_cancelling_a_trajectory_stops_that_robot_only(client, monkeypatch):
    calls = []
    monkeypatch.setattr(extensions.robot_client, "stop_mission",
                        lambda robot_id: calls.append(robot_id) or (True, "Stop forwarded"))

    response = client.delete("/api/robots/go2_2/trajectory")

    assert response.status_code == OK_CODE
    assert calls == ["go2_2"]


def status_message(status, current=0):
    return {"status": status, "current_waypoint": current, "waypoint_count": 2,
            "waypoints": [{"x": 1.0, "y": 2.0, "z": 0.0}, {"x": 3.0, "y": 4.0, "z": 0.0}],
            "message": "Waypoint 1 cannot be reached"}


def test_record_trajectory_reports_only_changes():
    robots = RobotClient("localhost", 9090, ["go2_1"])

    first = robots.record_trajectory("go2_1", status_message(3))

    assert first == {"id": "go2_1", "status": TrajectoryStatus.BLOCKED, "waypointIndex": 0, "waypointCount": 2,
                     "waypoints": [{"x": 1.0, "y": 2.0}, {"x": 3.0, "y": 4.0}],
                     "message": "Waypoint 1 cannot be reached", "patrol": False, "lap": 0,
                     "mode": TrajectoryMode.WAYPOINTS}
    assert robots.record_trajectory("go2_1", status_message(3)) is None
    assert robots.trajectories() == [first]


def test_an_idle_trajectory_is_not_listed():
    robots = RobotClient("localhost", 9090, ["go2_1"])

    robots.record_trajectory("go2_1", status_message(0))

    assert robots.trajectories() == []


def test_a_dashboard_that_connects_gets_the_current_trajectories(monkeypatch):
    trajectory = {"id": "go2_1", "status": "BLOCKED", "waypointIndex": 1, "waypointCount": 2,
                  "waypoints": [], "message": ""}
    monkeypatch.setattr(extensions.robot_client, "trajectories", lambda: [trajectory])

    received = extensions.socketio.test_client(app).get_received()

    assert {"name": SocketEvent.TRAJECTORY_UPDATE, "args": [trajectory], "namespace": "/"} in received


def test_a_refused_trajectory_says_which_field_is_wrong(client):
    body = {"waypoints": [{"x": 1.0, "y": 2.0}, {"x": "a", "y": 1}]}

    response = client.post("/api/robots/go2_1/trajectory", json=body)

    assert response.get_json()["message"] == "waypoints.1.x : un nombre est attendu"


def test_integer_coordinates_reach_the_robot_as_floats(client, monkeypatch):
    calls = []
    monkeypatch.setattr(extensions.robot_client, "follow_trajectory",
                        lambda robot_id, waypoints, mode: calls.append(waypoints) or (True, "Following"))

    client.post("/api/robots/go2_1/trajectory", json={"waypoints": [{"x": 1, "y": -2}]})

    assert calls == [[{"x": 1.0, "y": -2.0}]]
    assert all(isinstance(value, float) for value in calls[0][0].values())


def test_an_accepted_trajectory_is_not_a_mission(client, monkeypatch):
    def follow_trajectory(robot_id, waypoints, mode):
        emit_state_update(robot_id, RobotState.NAVIGATING)
        return True, "Following"

    monkeypatch.setattr(extensions.robot_client, "follow_trajectory", follow_trajectory)

    client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})
    client.post("/api/robots/go2_2/trajectory", json={"waypoints": WAYPOINTS, "mode": "DESTINATION"})
    emit_state_update("go2_1", RobotState.IDLE)
    emit_trajectory_update(_blocked("go2_2"))

    assert client.get("/api/missions").get_json() == {"missions": [], "total": 0}


def test_a_trajectory_to_a_destination_is_sent_as_such(client, monkeypatch):
    calls = []
    monkeypatch.setattr(extensions.robot_client, "follow_trajectory",
                        lambda robot_id, waypoints, mode: calls.append(mode) or (True, "Following"))

    client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS, "mode": "DESTINATION"})

    assert calls == [TrajectoryMode.DESTINATION]


def test_an_unknown_trajectory_mode_is_refused(client):
    response = client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS, "mode": "OTHER"})

    assert response.status_code == BAD_REQUEST_CODE


def test_the_robot_reports_the_mode_its_trajectory_was_sent_in(monkeypatch):
    robots = RobotClient("localhost", 9090, ["go2_1"])
    monkeypatch.setattr(robots, "_call", lambda *_: (True, "Following"))

    robots.follow_trajectory("go2_1", WAYPOINTS, TrajectoryMode.DESTINATION)

    assert robots.record_trajectory("go2_1", status_message(1))["mode"] == TrajectoryMode.DESTINATION


def test_a_refused_trajectory_keeps_the_previous_mode(monkeypatch):
    robots = RobotClient("localhost", 9090, ["go2_1"])
    monkeypatch.setattr(robots, "_call", lambda *_: (False, "The robot is busy"))

    robots.follow_trajectory("go2_1", WAYPOINTS, TrajectoryMode.DESTINATION)

    assert robots.record_trajectory("go2_1", status_message(1))["mode"] == TrajectoryMode.WAYPOINTS


def _blocked(robot_id="go2_1"):
    return {"id": robot_id, "status": TrajectoryStatus.BLOCKED, "waypointIndex": 1, "waypointCount": 2,
            "waypoints": WAYPOINTS, "message": "Waypoint 2 cannot be reached", "patrol": False, "lap": 0}


def test_an_exploration_is_still_listed_as_a_mission(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    client.post("/api/mission/start", json={"robots": ["go2_1"]})

    assert client.get("/api/missions").get_json()["missions"][0]["kind"] == MissionKind.EXPLORATION


def test_ending_the_mission_leaves_a_robot_following_its_trajectory(client, monkeypatch):
    stopped = []
    monkeypatch.setattr(extensions.robot_client, "stop_mission",
                        lambda robot_id: stopped.append(robot_id) or (True, "Mission stopped"))
    monkeypatch.setattr(extensions.robot_client, "is_following_trajectory", lambda robot_id: robot_id == "go2_2")

    response = client.post("/api/mission/stop", json={"robots": ["go2_1", "go2_2"]})

    assert response.status_code == OK_CODE
    assert stopped == ["go2_1"]
    assert list(response.get_json()["results"]) == ["go2_1"]


def test_ending_the_mission_with_only_trajectories_running_stops_nothing(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "stop_mission", lambda robot_id: pytest.fail("stopped"))
    monkeypatch.setattr(extensions.robot_client, "is_following_trajectory", lambda robot_id: True)

    response = client.post("/api/mission/stop", json={"robots": ["go2_1"]})

    assert response.status_code == MISSION_REFUSED_CODE


def test_a_robot_follows_its_trajectory_only_while_it_runs(monkeypatch):
    robots = RobotClient("localhost", 9090, ["go2_1"])

    robots.record_trajectory("go2_1", status_message(1))
    assert robots.is_following_trajectory("go2_1") is True

    robots.record_trajectory("go2_1", status_message(2))
    assert robots.is_following_trajectory("go2_1") is False
