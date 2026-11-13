from datetime import datetime

import extensions
import socket_events
from alert_logger import AlertLogger
from constants.http_status import BAD_REQUEST_CODE, OK_CODE
from constants.safety_alert import SafetyCause
from constants.socket_event import SocketEvent
from main import app
from robot_client import RobotClient


def client_seeing(position=None):
    client = RobotClient("localhost", 9090, ["go2_1"])
    if position is not None:
        client.record_state("go2_1", {"state": 1, "has_pose": True, "pose": {
            "position": {"x": position[0], "y": position[1], "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}})
    return client


def test_a_cliff_message_gives_its_cause_distance_and_edge():
    message = {"robot_id": "go2_1", "cause": 0, "distance": 0.8349999785423279,
               "has_position": True, "x": 68.7712, "y": -0.2049}
    assert client_seeing().alert("go2_1", message) == (
        SafetyCause.CLIFF, 0.83, {"x": 68.77, "y": -0.2})


def test_a_fall_is_placed_where_the_robot_was_last_seen():
    message = {"robot_id": "go2_1", "cause": 2, "distance": 0.0, "has_position": False}
    assert client_seeing((-6.384, 5.012)).alert("go2_1", message) == (
        SafetyCause.FALLEN, 0.0, {"x": -6.38, "y": 5.01})


def test_an_alert_with_nowhere_to_put_it_has_no_position():
    assert client_seeing().alert("go2_1", {"cause": 1, "distance": 0.0}) == (
        SafetyCause.SENSOR_SILENT, 0.0, None)


def test_a_cause_the_backend_does_not_know_is_still_an_alert():
    assert client_seeing().alert("go2_1", {"cause": 42})[0] == SafetyCause.UNKNOWN


def test_the_reason_for_an_error_is_kept_and_cleared_with_it():
    client = client_seeing()
    client.record_state("go2_1", {"state": 3, "reason": "Robot fell over (roll 88 deg, pitch 2 deg)"})
    assert client.reason("go2_1") == "Robot fell over (roll 88 deg, pitch 2 deg)"
    client.record_state("go2_1", {"state": 0})
    assert client.reason("go2_1") == ""


def test_an_alert_is_stored_with_its_robot_cause_and_time(tmp_path):
    logger = AlertLogger(tmp_path / "data" / "alerts.json")

    alert = logger.log("go2_2", SafetyCause.CLIFF, 0.83, {"x": 68.77, "y": -0.2})

    assert alert["id"] == 1
    assert (alert["robot"], alert["cause"], alert["distance"]) == ("go2_2", "CLIFF", 0.83)
    assert alert["position"] == {"x": 68.77, "y": -0.2}
    assert datetime.fromisoformat(alert["at"]).tzinfo is not None
    assert logger.alerts() == [alert]


def test_alerts_outlive_the_backend(tmp_path):
    path = tmp_path / "data" / "alerts.json"
    AlertLogger(path).log("go2_1", SafetyCause.CLIFF, 0.9)

    assert [alert["robot"] for alert in AlertLogger(path).alerts()] == ["go2_1"]


def test_the_newest_alerts_come_first_and_can_be_limited(tmp_path):
    logger = AlertLogger(tmp_path / "alerts.json")
    for robot_id in ("go2_1", "go2_2", "go2_1"):
        logger.log(robot_id, SafetyCause.CLIFF, 0.9)

    assert [alert["id"] for alert in logger.alerts()] == [3, 2, 1]
    assert [alert["id"] for alert in logger.alerts(limit=2)] == [3, 2]
    assert logger.count() == 3


def test_an_alert_reaches_the_dashboard_and_the_log():
    dashboard = extensions.socketio.test_client(app)
    dashboard.get_received()

    socket_events.emit_safety_alert("go2_1", SafetyCause.CLIFF, 0.83)

    received = [event for event in dashboard.get_received() if event["name"] == SocketEvent.SAFETY_ALERT]
    assert len(received) == 1
    alert = received[0]["args"][0]
    assert (alert["robot"], alert["cause"], alert["distance"]) == ("go2_1", "CLIFF", 0.83)
    assert alert["at"]
    assert extensions.alert_logger.alerts() == [alert]


def test_an_alert_during_a_mission_is_in_that_missions_events_with_its_position():
    extensions.mission_logger.start(["go2_1"])

    socket_events.emit_safety_alert("go2_1", SafetyCause.CLIFF, 0.83, {"x": 68.77, "y": -0.2})

    events = extensions.mission_logger.mission(1)["events"]
    assert [(event["robot"], event["event"], event["position"]) for event in events] == [
        ("go2_1", "ALERT_CLIFF", {"x": 68.77, "y": -0.2})]


def test_a_robot_in_maintenance_has_its_reason_logged_and_shown(monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "reason", lambda robot_id: "Robot fell over")
    dashboard = extensions.socketio.test_client(app)
    dashboard.get_received()
    extensions.mission_logger.start(["go2_1"])

    socket_events.emit_state_update("go2_1", "ERROR")

    events = extensions.mission_logger.mission(1)["events"]
    assert [(event["event"], event["reason"]) for event in events] == [("ERROR", "Robot fell over")]
    received = [event["args"][0] for event in dashboard.get_received()
                if event["name"] == SocketEvent.STATE_UPDATE]
    assert received == [{"id": "go2_1", "state": "ERROR", "reason": "Robot fell over"}]


def test_a_state_other_than_error_carries_no_reason():
    extensions.mission_logger.start(["go2_1"])

    socket_events.emit_state_update("go2_1", "EXPLORING")

    assert "reason" not in extensions.mission_logger.mission(1)["events"][0]


def test_an_alert_outside_a_mission_is_logged_all_the_same():
    socket_events.emit_safety_alert("go2_2", SafetyCause.SENSOR_SILENT, 0.0)

    assert extensions.mission_logger.count() == 0
    assert [alert["cause"] for alert in extensions.alert_logger.alerts()] == ["SENSOR_SILENT"]


def test_the_alerts_are_listed_newest_first(client):
    socket_events.emit_safety_alert("go2_1", SafetyCause.CLIFF, 0.83)
    socket_events.emit_safety_alert("go2_2", SafetyCause.CLIFF, 0.9)

    response = client.get("/api/alerts")

    assert response.status_code == OK_CODE
    body = response.get_json()
    assert body["total"] == 2
    assert [alert["robot"] for alert in body["alerts"]] == ["go2_2", "go2_1"]
    assert [alert["robot"] for alert in client.get("/api/alerts?limit=1").get_json()["alerts"]] == ["go2_2"]


def test_a_limit_that_is_not_a_positive_integer_is_refused(client):
    assert client.get("/api/alerts?limit=0").status_code == BAD_REQUEST_CODE
    assert client.get("/api/alerts?limit=many").status_code == BAD_REQUEST_CODE
