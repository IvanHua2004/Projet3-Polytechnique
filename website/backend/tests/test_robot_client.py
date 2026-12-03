import pytest

import robot_client as robot_client_module
from constants.robot_state import RobotState
from constants.server import OFFLINE_TIMEOUT_SEC
from robot_client import RobotClient

IDLE_MESSAGE = {"state": 0, "battery_percent": 80.0}
EXPLORING_MESSAGE = {"state": 1, "battery_percent": 79.0}
STARTING_MESSAGE = {"state": 5, "battery_percent": 80.0}


@pytest.fixture
def clock(monkeypatch):
    now = [1000.0]
    monkeypatch.setattr(robot_client_module.time, "monotonic", lambda: now[0])
    return now


@pytest.fixture
def client():
    return RobotClient("localhost", 9090, ["go2_1", "go2_2"])


def states(client):
    return {robot["id"]: robot["state"] for robot in client.robots()}


def test_a_robot_is_offline_until_it_reports(client):
    assert states(client) == {"go2_1": RobotState.OFFLINE, "go2_2": RobotState.OFFLINE}


def test_record_state_returns_the_state_only_when_it_changes(client, clock):
    assert client.record_state("go2_1", IDLE_MESSAGE) == RobotState.IDLE
    assert client.record_state("go2_1", IDLE_MESSAGE) is None
    assert client.record_state("go2_1", EXPLORING_MESSAGE) == RobotState.EXPLORING
    assert client.robots()[0] == {
        "id": "go2_1",
        "state": RobotState.EXPLORING,
        "battery": 79.0,
        "distanceToHome": None,
        "reason": "",
    }


def test_a_robot_that_keeps_reporting_stays_online(client, clock):
    client.record_state("go2_1", IDLE_MESSAGE)
    clock[0] += OFFLINE_TIMEOUT_SEC - 1
    client.record_state("go2_1", IDLE_MESSAGE)
    clock[0] += OFFLINE_TIMEOUT_SEC - 1

    assert client.mark_silent_robots_offline() == []
    assert states(client)["go2_1"] == RobotState.IDLE


def test_a_silent_robot_is_marked_offline_once(client, clock):
    client.record_state("go2_1", IDLE_MESSAGE)
    clock[0] += OFFLINE_TIMEOUT_SEC + 1

    assert client.mark_silent_robots_offline() == ["go2_1"]
    assert client.robots()[0] == {"id": "go2_1", "state": RobotState.OFFLINE, "battery": None, 'distanceToHome': None}
    assert client.mark_silent_robots_offline() == []


def test_a_robot_counts_as_offline_for_the_time_since_its_last_message(client, clock):
    client.record_state("go2_1", IDLE_MESSAGE)
    clock[0] += 30
    client.mark_silent_robots_offline()

    assert client.robots_offline_for(60) == []
    clock[0] += 31
    assert client.robots_offline_for(60) == ["go2_1"]
    client.record_state("go2_1", IDLE_MESSAGE)
    assert client.robots_offline_for(60) == []


def test_an_offline_robot_comes_back_on_its_next_message(client, clock):
    client.record_state("go2_1", IDLE_MESSAGE)
    clock[0] += OFFLINE_TIMEOUT_SEC + 1
    client.mark_silent_robots_offline()

    assert client.record_state("go2_1", IDLE_MESSAGE) == RobotState.IDLE


def test_a_pending_mission_start_is_reported_as_starting(client, clock):
    assert client.record_state("go2_1", STARTING_MESSAGE) == RobotState.STARTING


def message_with_pose(x, y, z_rotation, w_rotation):
    return {**IDLE_MESSAGE, "has_pose": True, "pose": {
        "position": {"x": x, "y": y, "z": 0.0},
        "orientation": {"x": 0.0, "y": 0.0, "z": z_rotation, "w": w_rotation}}}


def test_a_robot_has_no_position_until_it_reports_one(client, clock):
    client.record_state("go2_1", IDLE_MESSAGE)
    assert client.positions() == []


def test_a_reported_position_is_kept_with_its_heading(client, clock):
    client.record_state("go2_2", message_with_pose(2.5, -1.0, 0.7071068, 0.7071068))

    [position] = client.positions()
    assert (position["id"], position["x"], position["y"]) == ("go2_2", 2.5, -1.0)
    assert position["yaw"] == pytest.approx(1.5707963, abs=1e-6)


def test_a_robot_that_loses_its_position_is_removed(client, clock):
    client.record_state("go2_1", message_with_pose(1.0, 1.0, 0.0, 1.0))
    client.record_state("go2_1", {**IDLE_MESSAGE, "has_pose": False})
    assert client.positions() == []


def test_a_robot_marked_offline_loses_its_position(client, clock):
    client.record_state("go2_1", message_with_pose(1.0, 1.0, 0.0, 1.0))
    clock[0] += OFFLINE_TIMEOUT_SEC + 1

    client.mark_silent_robots_offline()

    assert client.positions() == []


def test_the_last_reported_mission_distance_is_kept(client, clock):
    assert client.mission_distance("go2_1") is None

    client.record_state("go2_1", {**EXPLORING_MESSAGE, "mission_distance": 3.5})
    client.record_state("go2_1", {**IDLE_MESSAGE, "mission_distance": 8.25})

    assert client.mission_distance("go2_1") == 8.25
    assert client.mission_distance("go2_2") is None


def test_record_battery_reports_battery_changes(client):
    assert client.record_battery("go2_1", {"battery_percent": 95.42}) == 95.4
    assert client.record_battery("go2_1", {"battery_percent": 95.41}) is None
    assert client.record_battery("go2_1", {"battery_percent": 95.28}) == 95.3
    assert client.record_battery("go2_1", {}) is None


def test_send_heartbeat_returns_false_when_ros_not_connected(client):
    class FakeRos:
        is_connected = False

    client._ros = FakeRos()
    assert client.send_heartbeat("go2_1") is False
    assert client.send_heartbeats() == []


def test_send_heartbeat_publishes_when_connected(client, monkeypatch):
    published = []

    class FakeRos:
        is_connected = True

    class FakeTopic:

        def __init__(self, robot_id):
            self.robot_id = robot_id

        def publish(self, msg):
            published.append(self.robot_id)

    client._ros = FakeRos()
    for robot_id in client.robot_ids:
        client._robots[robot_id] = client._robots[robot_id]._replace(heartbeat=FakeTopic(robot_id))

    assert client.send_heartbeat("go2_1") is True
    assert published == ["go2_1"]

    sent = client.send_heartbeats()
    assert sent == ["go2_1", "go2_2"]
    assert published == ["go2_1", "go2_1", "go2_2"]
