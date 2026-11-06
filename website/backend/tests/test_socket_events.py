import extensions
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
