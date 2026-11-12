from datetime import datetime

import extensions
import socket_events
from alert_logger import AlertLogger
from constants.http_status import BAD_REQUEST_CODE, OK_CODE
from constants.safety_alert import SafetyCause
from constants.socket_event import SocketEvent
from main import app
from robot_client import RobotClient


def test_a_cliff_message_names_its_cause_and_distance():
    assert RobotClient.alert({"robot_id": "go2_1", "cause": 0, "distance": 0.8349999785423279}) == (
        SafetyCause.CLIFF, 0.83)


def test_a_silent_sensor_has_no_distance():
    assert RobotClient.alert({"robot_id": "go2_1", "cause": 1, "distance": 0.0}) == (
        SafetyCause.SENSOR_SILENT, 0.0)


def test_a_cause_the_backend_does_not_know_is_still_an_alert():
    assert RobotClient.alert({"cause": 42}) == (SafetyCause.UNKNOWN, 0.0)


def test_an_alert_is_stored_with_its_robot_cause_and_time(tmp_path):
    logger = AlertLogger(tmp_path / "data" / "alerts.json")

    alert = logger.log("go2_2", SafetyCause.CLIFF, 0.83)

    assert alert["id"] == 1
    assert (alert["robot"], alert["cause"], alert["distance"]) == ("go2_2", "CLIFF", 0.83)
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


def test_an_alert_during_a_mission_is_in_that_missions_events():
    extensions.mission_logger.start(["go2_1"])

    socket_events.emit_safety_alert("go2_1", SafetyCause.CLIFF, 0.83)

    events = extensions.mission_logger.mission(1)["events"]
    assert [(event["robot"], event["event"]) for event in events] == [("go2_1", "ALERT_CLIFF")]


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
