import pytest

import extensions
import fleet
import socket_events
from constants.geofence import GEOFENCE_LOCKED_MESSAGE, RESEND_ATTEMPTS
from constants.http_status import (
    BAD_REQUEST_CODE,
    MISSION_REFUSED_CODE,
    OK_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from geofence import FleetGeofence
from main import app
from robot_client import RobotClient, RobotUnavailable

ZONE = {"min": {"x": -1.0, "y": -2.0}, "max": {"x": 3.0, "y": 1.0}}
OTHER_ZONE = {"min": {"x": 0.0, "y": 0.0}, "max": {"x": 2.0, "y": 2.0}}


@pytest.fixture
def robots(monkeypatch):
    """Every robot takes every zone; the calls are recorded as (robot_id, zone, validate_only)."""
    calls = []

    def set_geofence(robot_id, zone, validate_only=False):
        calls.append((robot_id, zone, validate_only))
        return True, "This robot can take the zone" if validate_only else "Safety zone set"

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)
    return calls


@pytest.fixture
def resends(monkeypatch):
    sent = []
    monkeypatch.setattr(fleet, "resend_geofence", sent.append)
    return sent


@pytest.fixture
def no_sleep(monkeypatch):
    monkeypatch.setattr(socket_events.socketio, "sleep", lambda _: None)


def online(monkeypatch, *robot_ids):
    real_state = extensions.robot_client.state
    monkeypatch.setattr(extensions.robot_client, "state",
                        lambda robot_id: RobotState.IDLE if robot_id in robot_ids else real_state(robot_id))


def test_there_is_no_zone_at_first(client):
    response = client.get("/api/geofence")

    assert response.status_code == OK_CODE
    assert response.get_json() == {"zone": None}


def test_a_zone_is_checked_by_every_robot_then_set_on_every_robot(client, robots):
    response = client.put("/api/geofence", json=ZONE)

    assert response.status_code == OK_CODE, response.get_json()
    ids = extensions.robot_client.robot_ids
    assert robots == [(robot_id, ZONE, True) for robot_id in ids] + [(robot_id, ZONE, False) for robot_id in ids]
    body = response.get_json()
    assert body["zone"] == ZONE
    assert all(result["accepted"] for result in body["results"].values())
    assert client.get("/api/geofence").get_json() == {"zone": ZONE}


def test_the_zone_outlives_a_restart(tmp_path):
    path = tmp_path / "geofence.json"
    FleetGeofence(path).store(ZONE)

    assert FleetGeofence(path).zone == ZONE


def test_the_dashboard_hears_of_a_new_zone(client, robots):
    dashboard = extensions.socketio.test_client(app)
    dashboard.get_received()

    client.put("/api/geofence", json=ZONE)

    received = dashboard.get_received()
    assert {"name": SocketEvent.GEOFENCE_UPDATE, "args": [{"zone": ZONE}], "namespace": "/"} in received


def test_a_dashboard_that_connects_gets_the_current_zone():
    extensions.geofence.store(ZONE)

    received = extensions.socketio.test_client(app).get_received()

    assert {"name": SocketEvent.GEOFENCE_UPDATE, "args": [{"zone": ZONE}], "namespace": "/"} in received


@pytest.mark.parametrize("body", [
    {},
    [],
    {"min": {"x": 0.0, "y": 0.0}},
    {"min": {"x": 0.0, "y": 0.0}, "max": {"x": "3", "y": 2.0}},
    {"min": {"x": 0.0, "y": 0.0}, "max": {"x": True, "y": 2.0}},
    {"min": {"x": 3.0, "y": 0.0}, "max": {"x": 0.0, "y": 2.0}},
    {"min": {"x": 0.0, "y": 0.0}, "max": {"x": 1.0, "y": 5.0}},
    {"min": {"x": 0.0, "y": 0.0}, "max": {"x": 1.5, "y": 2.0}},
    {"min": {"x": -1.7e308, "y": 0.0}, "max": {"x": 1.7e308, "y": 2.0}},
])
def test_a_bad_zone_is_refused_before_reaching_the_robots(client, monkeypatch, body):
    def set_geofence(*_, **__):
        raise AssertionError("the robots must not be called")

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)

    assert client.put("/api/geofence", json=body).status_code == BAD_REQUEST_CODE
    assert extensions.geofence.zone is None


def test_a_zone_too_small_says_so(client):
    response = client.put("/api/geofence", json={"min": {"x": 0, "y": 0}, "max": {"x": 1.5, "y": 2}})

    assert response.get_json()["message"] == "La zone doit couvrir au moins 4 m², et non 3,00 m²"


def test_a_two_metre_square_is_not_refused_for_rounding(client, robots):
    square = {"min": {"x": -6.1, "y": -5.1}, "max": {"x": -4.1, "y": -3.1}}

    assert client.put("/api/geofence", json=square).status_code == OK_CODE


def test_a_zone_one_robot_refuses_is_set_on_none(client, monkeypatch):
    calls = []

    def set_geofence(robot_id, zone, validate_only=False):
        calls.append((robot_id, validate_only))
        if robot_id == "go2_2":
            return False, "The zone must contain this robot's base, at (2.50, 0.00)"
        return True, "This robot can take the zone"

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)
    extensions.geofence.store(OTHER_ZONE)

    response = client.put("/api/geofence", json=ZONE)

    assert response.status_code == MISSION_REFUSED_CODE
    body = response.get_json()
    assert body["message"] == "go2_2 : The zone must contain this robot's base, at (2.50, 0.00)"
    assert body["zone"] == OTHER_ZONE
    assert all(validate_only for _, validate_only in calls)
    assert extensions.geofence.zone == OTHER_ZONE


def test_a_zone_no_robot_can_hear_answers_503(client, monkeypatch):
    def set_geofence(*_, **__):
        raise RobotUnavailable("Robots' rosbridge not reachable")

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)

    response = client.put("/api/geofence", json=ZONE)

    assert response.status_code == ROBOT_UNAVAILABLE_CODE
    assert extensions.geofence.zone is None


def test_an_offline_robot_does_not_hold_the_others_back(client, monkeypatch):
    applied = []

    def set_geofence(robot_id, zone, validate_only=False):
        if robot_id == "go2_2":
            raise RobotUnavailable("Robot did not answer /go2_2/set_geofence")
        if not validate_only:
            applied.append(robot_id)
        return True, "ok"

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)

    response = client.put("/api/geofence", json=ZONE)

    assert response.status_code == OK_CODE
    assert applied == ["go2_1"]
    assert response.get_json()["results"]["go2_2"]["accepted"] is False
    assert extensions.geofence.zone == ZONE


def test_an_online_robot_that_does_not_answer_stops_the_zone(client, monkeypatch):
    def set_geofence(robot_id, zone, validate_only=False):
        if robot_id == "go2_2":
            raise RobotUnavailable("Robot did not answer /go2_2/set_geofence")
        return True, "ok"

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)
    online(monkeypatch, "go2_1", "go2_2")

    response = client.put("/api/geofence", json=ZONE)

    assert response.status_code == ROBOT_UNAVAILABLE_CODE
    assert response.get_json()["message"] == "go2_2 : Robot did not answer /go2_2/set_geofence"
    assert extensions.geofence.zone is None


def test_an_online_robot_that_misses_the_change_gets_it_again(client, monkeypatch, resends):
    def set_geofence(robot_id, zone, validate_only=False):
        if robot_id == "go2_2" and not validate_only:
            raise RobotUnavailable("Robot did not answer /go2_2/set_geofence")
        return True, "ok"

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)
    online(monkeypatch, "go2_1", "go2_2")

    assert client.put("/api/geofence", json=ZONE).status_code == OK_CODE
    assert resends == ["go2_2"]
    assert extensions.geofence.zone == ZONE


def test_a_removed_zone_is_removed_from_every_robot(client, robots, resends):
    extensions.geofence.store(ZONE)

    response = client.delete("/api/geofence")

    assert response.status_code == OK_CODE
    assert robots == [(robot_id, None, False) for robot_id in extensions.robot_client.robot_ids]
    assert client.get("/api/geofence").get_json() == {"zone": None}
    assert resends == []


def test_no_zone_can_be_set_while_the_fleet_returns_home(client, robots, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "state", lambda robot_id: RobotState.RETURNING)

    response = client.put("/api/geofence", json=ZONE)

    assert response.status_code == MISSION_REFUSED_CODE
    assert response.get_json()["message"] == GEOFENCE_LOCKED_MESSAGE
    assert robots == []
    assert extensions.geofence.zone is None


def test_a_robot_back_online_gets_the_zone_again_once_it_can_take_it(monkeypatch, no_sleep):
    answers = iter([(False, "This robot's base is not known yet"), (True, "Safety zone set")])
    calls = []

    def set_geofence(robot_id, zone, validate_only=False):
        calls.append((robot_id, zone, validate_only))
        return next(answers)

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)
    extensions.geofence.store(ZONE)

    socket_events.send_geofence("go2_1")

    assert calls == [("go2_1", ZONE, False)] * 2


def test_a_resend_gives_up_after_a_while(monkeypatch, no_sleep):
    calls = []
    monkeypatch.setattr(extensions.robot_client, "set_geofence",
                        lambda robot_id, zone, validate_only=False: calls.append(robot_id) or (False, "no"))
    extensions.geofence.store(ZONE)

    socket_events.send_geofence("go2_1")

    assert len(calls) == RESEND_ATTEMPTS


def test_a_resend_sends_the_zone_set_meanwhile(monkeypatch, no_sleep):
    calls = []

    def set_geofence(robot_id, zone, validate_only=False):
        calls.append(zone)
        if len(calls) == 1:
            extensions.geofence.store(OTHER_ZONE)
            return False, "This robot's base is not known yet"
        return True, "Safety zone set"

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)
    extensions.geofence.store(ZONE)

    socket_events.send_geofence("go2_1")

    assert calls == [ZONE, OTHER_ZONE]


def test_only_the_newest_resend_of_a_robot_keeps_going(monkeypatch, no_sleep):
    tasks = []
    monkeypatch.setattr(socket_events.socketio, "start_background_task", lambda *task: tasks.append(task))
    calls = []
    monkeypatch.setattr(extensions.robot_client, "set_geofence",
                        lambda robot_id, zone, validate_only=False: calls.append(robot_id) or (False, "no"))

    socket_events.resend_geofence("go2_1")
    socket_events.resend_geofence("go2_1")
    stale, newest = tasks
    stale[0](*stale[1:])

    assert calls == []
    newest[0](*newest[1:])
    assert len(calls) == RESEND_ATTEMPTS


def test_the_zone_reaches_the_robot_as_its_four_corners():
    assert RobotClient.zone_vertices(ZONE) == [
        {"x": -1.0, "y": -2.0, "z": 0.0}, {"x": 3.0, "y": -2.0, "z": 0.0},
        {"x": 3.0, "y": 1.0, "z": 0.0}, {"x": -1.0, "y": 1.0, "z": 0.0}]
    assert RobotClient.zone_vertices(None) == []


def test_a_robot_is_reported_online_each_time_it_is_heard_again(monkeypatch):
    robots = RobotClient("localhost", 9090, ["go2_1"])
    subscribed = {}
    monkeypatch.setattr(robots, "_subscribe_robots",
                        lambda on_message, *_: subscribed.update(on_message=on_message))
    monkeypatch.setattr(robots._ros, "run", lambda timeout: None)
    online_ids = []

    robots.connect(on_state=lambda *_: None, on_online=online_ids.append)
    subscribed["on_message"]("go2_1", {"state": 0, "battery_percent": 90.0})
    subscribed["on_message"]("go2_1", {"state": 0, "battery_percent": 90.0})
    assert online_ids == ["go2_1"]

    monkeypatch.setattr(robots, "_last_seen", {"go2_1": float("-inf")})
    robots.mark_silent_robots_offline()
    subscribed["on_message"]("go2_1", {"state": 0, "battery_percent": 90.0})
    assert online_ids == ["go2_1", "go2_1"]


def test_return_to_base_clears_geofence_and_notifies_clients(client, robots, monkeypatch):
    emitted = []
    monkeypatch.setattr(extensions.robot_client, "return_home", lambda robot_id: (True, "ok"))
    monkeypatch.setattr(socket_events.socketio, "emit", lambda event, data=None: emitted.append((event, data)))
    extensions.geofence.store(ZONE)

    response = client.post("/api/missions/return-to-base")

    assert response.status_code == OK_CODE
    assert extensions.geofence.zone is None
    assert robots == [("go2_1", None, False), ("go2_2", None, False)]
    assert (SocketEvent.GEOFENCE_UPDATE, {"zone": None}) in emitted


def test_autonomous_returning_state_clears_geofence(robots, monkeypatch):
    emitted = []
    monkeypatch.setattr(extensions.robot_client, "return_home", lambda robot_id: (True, "ok"))
    monkeypatch.setattr(socket_events.socketio, "emit", lambda event, data=None: emitted.append((event, data)))
    monkeypatch.setattr(fleet.socketio, "start_background_task", lambda task, *args: task(*args))
    extensions.geofence.store(ZONE)

    fleet.on_state("go2_1", RobotState.RETURNING)

    assert extensions.geofence.zone is None
    assert robots == [("go2_1", None, False), ("go2_2", None, False)]
    assert (SocketEvent.GEOFENCE_UPDATE, {"zone": None}) in emitted
