import extensions
import robot_client as robot_client_module
import socket_events
from constants.robot_state import RobotState
from constants.server import MISSION_OFFLINE_TIMEOUT_SEC
from constants.socket_event import SocketEvent
from main import app


def test_a_dashboard_that_connects_gets_each_robot_current_state(monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "robots",
                        lambda: [{"id": "go2_1", "state": "IDLE", "battery": 80.0}])

    received = extensions.socketio.test_client(app).get_received()

    assert {"name": SocketEvent.STATE_UPDATE, "args": [{"id": "go2_1", "state": "IDLE"}],
            "namespace": "/"} in received
    assert {"name": SocketEvent.BATTERY_UPDATE, "args": [{"id": "go2_1", "battery": 80.0}],
            "namespace": "/"} in received


def test_a_robot_offline_past_the_timeout_no_longer_holds_its_mission_open(monkeypatch):
    now = [1000.0]
    monkeypatch.setattr(robot_client_module.time, "monotonic", lambda: now[0])
    for attribute in ("_last_seen", "_positions", "_slopes", "_last_emitted_battery"):
        monkeypatch.setattr(extensions.robot_client, attribute, {})
    monkeypatch.setattr(extensions.robot_client, "_status", dict(extensions.robot_client._status))
    extensions.robot_client.record_state("go2_1", {"state": 1, "battery_percent": 80.0})
    extensions.mission_logger.start(["go2_1"])

    now[0] += MISSION_OFFLINE_TIMEOUT_SEC / 2
    socket_events.check_offline_robots()
    assert extensions.mission_logger.running_robots() == {"go2_1"}

    now[0] += MISSION_OFFLINE_TIMEOUT_SEC
    socket_events.check_offline_robots()
    assert extensions.mission_logger.running_robots() == set()
    assert [event["event"] for event in extensions.mission_logger.mission(1)["events"]] == [RobotState.OFFLINE]
