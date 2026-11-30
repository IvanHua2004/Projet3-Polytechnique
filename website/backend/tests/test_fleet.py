import pytest

import extensions
import fleet
from constants.http_status import OK_CODE
from constants.robot_state import RobotState

ZONE = {"min": {"x": -1.0, "y": -2.0}, "max": {"x": 3.0, "y": 1.0}}


@pytest.fixture
def calls(monkeypatch):
    sent = []

    def set_geofence(robot_id, zone, validate_only=False):
        sent.append(("zone", robot_id, zone))
        return True, "ok"

    def return_home(robot_id):
        sent.append(("home", robot_id))
        return True, "ok"

    monkeypatch.setattr(extensions.robot_client, "set_geofence", set_geofence)
    monkeypatch.setattr(extensions.robot_client, "return_home", return_home)
    monkeypatch.setattr(fleet.socketio, "start_background_task", lambda task, *args: task(*args))
    monkeypatch.setattr(fleet, "emit_state_update", lambda robot_id, state: None)
    monkeypatch.setattr(fleet, "emit_geofence_update", lambda: None)
    return sent


def states(monkeypatch, **by_robot):
    monkeypatch.setattr(extensions.robot_client, "state", lambda robot_id: by_robot.get(robot_id, RobotState.IDLE))


def test_return_to_base_removes_the_zone_then_sends_every_robot_home(client, calls, monkeypatch):
    states(monkeypatch)
    extensions.geofence.store(ZONE)

    response = client.post("/api/missions/return-to-base", json={"robots": ["go2_1"]})

    ids = extensions.robot_client.robot_ids
    assert response.status_code == OK_CODE
    assert calls[:len(ids)] == [("zone", robot_id, None) for robot_id in ids]
    assert sorted(calls[len(ids):]) == [("home", robot_id) for robot_id in sorted(ids)]
    assert extensions.geofence.zone is None


def test_a_robot_that_heads_home_by_itself_takes_the_fleet_with_it(calls, monkeypatch):
    states(monkeypatch, go2_1=RobotState.RETURNING)
    extensions.geofence.store(ZONE)

    fleet.on_state("go2_1", RobotState.RETURNING)

    others = [robot_id for robot_id in extensions.robot_client.robot_ids if robot_id != "go2_1"]
    assert [call for call in calls if call[0] == "home"] == [("home", robot_id) for robot_id in others]
    assert extensions.geofence.zone is None


def test_a_fleet_already_on_its_way_is_left_alone(calls, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "state", lambda robot_id: RobotState.RETURNING)

    fleet.on_state("go2_1", RobotState.RETURNING)

    assert calls == []


def test_other_states_send_nothing(calls, monkeypatch):
    states(monkeypatch)
    extensions.geofence.store(ZONE)

    fleet.on_state("go2_1", RobotState.EXPLORING)

    assert calls == []
    assert extensions.geofence.zone == ZONE
