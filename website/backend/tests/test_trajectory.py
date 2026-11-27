import pytest

import extensions
from constants.http_status import (
    BAD_REQUEST_CODE,
    MISSION_REFUSED_CODE,
    OK_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import MissionKind
from constants.mission_record_status import MissionRecordStatus
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from constants.trajectory import MAX_WAYPOINTS, TRAJECTORY_BLOCKED_EVENT, TrajectoryStatus
from main import app
from robot_client import RobotClient, RobotUnavailable
from socket_events import emit_state_update, emit_trajectory_update

WAYPOINTS = [{"x": 1.0, "y": 2.0}, {"x": -0.5, "y": 3.25}]


def test_a_trajectory_is_sent_to_the_selected_robot(client, monkeypatch):
    calls = []
    monkeypatch.setattr(extensions.robot_client, "follow_trajectory",
                        lambda robot_id, waypoints: calls.append((robot_id, waypoints)) or (True, "Following"))

    response = client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})

    assert response.status_code == OK_CODE
    assert response.get_json() == {"id": "go2_1", "accepted": True, "message": "Following"}
    assert calls == [("go2_1", WAYPOINTS)]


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
                     "message": "Waypoint 1 cannot be reached", "patrol": False, "lap": 0}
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

    assert response.get_json()["message"] == "waypoints.1.x: Input should be a valid number"


def test_integer_coordinates_reach_the_robot_as_floats(client, monkeypatch):
    calls = []
    monkeypatch.setattr(extensions.robot_client, "follow_trajectory",
                        lambda robot_id, waypoints: calls.append(waypoints) or (True, "Following"))

    client.post("/api/robots/go2_1/trajectory", json={"waypoints": [{"x": 1, "y": -2}]})

    assert calls == [[{"x": 1.0, "y": -2.0}]]
    assert all(isinstance(value, float) for value in calls[0][0].values())


def test_an_accepted_trajectory_is_recorded_as_a_mission_until_the_robot_is_idle(client, monkeypatch):
    def follow_trajectory(robot_id, waypoints):
        emit_state_update(robot_id, RobotState.NAVIGATING)
        return True, "Following"

    monkeypatch.setattr(extensions.robot_client, "follow_trajectory", follow_trajectory)

    client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})
    emit_state_update("go2_1", RobotState.IDLE)
    emit_state_update("go2_1", RobotState.NAVIGATING)

    missions = client.get("/api/missions").get_json()["missions"]
    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [(mission["id"], mission["kind"]) for mission in missions] == [(1, MissionKind.TRAJECTORY)]
    assert [(event["robot"], event["event"]) for event in events] == [("go2_1", "NAVIGATING"), ("go2_1", "IDLE")]


def test_a_refused_trajectory_is_not_recorded_as_a_mission(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "follow_trajectory", lambda *_: (False, "The robot is busy"))

    client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})

    assert client.get("/api/missions").get_json()["total"] == 0


def test_an_exploration_is_listed_as_such(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    client.post("/api/mission/start", json={"robots": ["go2_1"]})

    assert client.get("/api/missions").get_json()["missions"][0]["kind"] == MissionKind.EXPLORATION


def test_trajectories_sent_to_two_robots_are_two_missions(client, monkeypatch):
    def follow_trajectory(robot_id, waypoints):
        emit_state_update(robot_id, RobotState.NAVIGATING)
        return True, "Following"

    monkeypatch.setattr(extensions.robot_client, "follow_trajectory", follow_trajectory)

    client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})
    client.post("/api/robots/go2_2/trajectory", json={"waypoints": WAYPOINTS})
    emit_state_update("go2_1", RobotState.IDLE)
    emit_state_update("go2_2", RobotState.IDLE)

    for mission_id, robot_id in ((1, "go2_1"), (2, "go2_2")):
        events = client.get(f"/api/missions/{mission_id}/logs").get_json()["events"]
        assert [(event["robot"], event["event"]) for event in events] == [
            (robot_id, "NAVIGATING"), (robot_id, "IDLE")]


def _blocked(robot_id="go2_1"):
    return {"id": robot_id, "status": TrajectoryStatus.BLOCKED, "waypointIndex": 1, "waypointCount": 2,
            "waypoints": WAYPOINTS, "message": "Waypoint 2 cannot be reached"}


def _follow(client, monkeypatch):
    def follow_trajectory(robot_id, waypoints):
        emit_state_update(robot_id, RobotState.NAVIGATING)
        return True, "Following"

    monkeypatch.setattr(extensions.robot_client, "follow_trajectory", follow_trajectory)
    client.post("/api/robots/go2_1/trajectory", json={"waypoints": WAYPOINTS})


@pytest.mark.parametrize("idle_first", [False, True])
def test_a_blocked_trajectory_fails_its_mission(client, monkeypatch, idle_first):
    _follow(client, monkeypatch)
    if idle_first:
        emit_state_update("go2_1", RobotState.IDLE)
    emit_trajectory_update(_blocked())
    if not idle_first:
        emit_state_update("go2_1", RobotState.IDLE)

    mission = client.get("/api/missions/1/logs").get_json()
    assert mission["status"] == MissionRecordStatus.FAILED
    assert client.get("/api/missions").get_json()["missions"][0]["status"] == MissionRecordStatus.FAILED
    assert [event["robot"] for event in mission["events"] if event["event"] == TRAJECTORY_BLOCKED_EVENT] == ["go2_1"]


def test_a_completed_trajectory_finishes_its_mission(client, monkeypatch):
    _follow(client, monkeypatch)
    emit_state_update("go2_1", RobotState.IDLE)

    assert client.get("/api/missions/1/logs").get_json()["status"] == MissionRecordStatus.FINISHED


def test_a_blocked_trajectory_is_logged_once(client, monkeypatch):
    _follow(client, monkeypatch)
    emit_state_update("go2_1", RobotState.IDLE)
    emit_trajectory_update(_blocked())
    emit_trajectory_update(_blocked())

    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["event"] for event in events].count(TRAJECTORY_BLOCKED_EVENT) == 1


def test_a_blocked_trajectory_leaves_an_exploration_alone(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    client.post("/api/mission/start", json={"robots": ["go2_1"]})
    emit_state_update("go2_1", RobotState.EXPLORING)

    emit_trajectory_update(_blocked())

    assert all(event["event"] != TRAJECTORY_BLOCKED_EVENT
               for event in client.get("/api/missions/1/logs").get_json()["events"])
