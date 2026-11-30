import socket_events
from constants.slope import Slope
from constants.socket_event import SocketEvent
from robot_client import RobotClient

POSE = {"position": {"x": 47.0, "y": 0.0, "z": 0.0}, "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}


def connected(monkeypatch):
    robots = RobotClient("localhost", 9090, ["go2_1", "go2_2"])
    subscribed = {}
    monkeypatch.setattr(robots, "_subscribe_robots",
                        lambda on_message, *_: subscribed.update(on_message=on_message))
    monkeypatch.setattr(robots._ros, "run", lambda timeout: None)
    slopes = []
    robots.connect(on_state=lambda *_: None, on_slope=lambda robot_id, slope: slopes.append((robot_id, slope)))
    return robots, subscribed["on_message"], slopes


def message(slope):
    return {"state": 7, "battery_percent": 90.0, "has_pose": True, "pose": POSE, "slope": slope}


def test_a_change_of_slope_is_reported_at_once_and_only_once(monkeypatch):
    robots, on_message, slopes = connected(monkeypatch)

    for code in (0, 1, 1, 2, 0):
        on_message("go2_1", message(code))

    assert slopes == [("go2_1", Slope.UP), ("go2_1", Slope.DOWN), ("go2_1", Slope.FLAT)]


def test_the_slope_goes_with_each_position(monkeypatch):
    robots, on_message, _ = connected(monkeypatch)

    on_message("go2_1", message(2))

    assert robots.positions()[0]["slope"] == Slope.DOWN
    assert robots.slopes() == {"go2_1": Slope.DOWN, "go2_2": Slope.FLAT}


def test_a_robot_without_the_field_is_on_flat_ground(monkeypatch):
    robots, on_message, slopes = connected(monkeypatch)

    on_message("go2_1", {"state": 0, "battery_percent": 90.0})

    assert slopes == []
    assert robots.slopes()["go2_1"] == Slope.FLAT


def test_a_robot_gone_silent_is_no_longer_on_a_slope(monkeypatch):
    robots, on_message, _ = connected(monkeypatch)
    on_message("go2_1", message(1))

    monkeypatch.setattr(robots, "_last_seen", {"go2_1": float("-inf")})
    robots.mark_silent_robots_offline()

    assert robots.slopes()["go2_1"] == Slope.FLAT


def test_the_dashboard_hears_of_each_slope(monkeypatch):
    emitted = []
    monkeypatch.setattr(socket_events.socketio, "emit", lambda event, data=None: emitted.append((event, data)))

    socket_events.emit_slope_update("go2_1", Slope.UP)

    assert emitted == [(SocketEvent.SLOPE_UPDATE, {"id": "go2_1", "slope": "UP"})]
