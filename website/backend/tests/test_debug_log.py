"""The 1 Hz debug log (R.C.1): what each robot reports, in the backend's output and in its running mission."""

import logging

import pytest

import extensions
import robot_client as robot_client_module
import socket_events
from constants.http_status import NOT_FOUND_CODE
from constants.mission import DEBUG_LOG_EXTENSION, DEBUG_LOG_FOLDER, DEBUG_LOG_PERIOD_SEC, DEBUG_LOGGER_NAME
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from debug_log import describe
from mission_logger import MissionLogger
from robot_client import RobotClient

EXPLORING_MESSAGE = {
    "state": 1, "battery_percent": 87.345, "has_pose": True, "mission_distance": 12.3456,
    "distance_to_home": 4.2049, "slope": 1, "reason": "",
    "pose": {"position": {"x": 1.234, "y": -0.456, "z": 0.0},
             "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
}
REPORT = {
    "robot": "go2_1", "state": RobotState.EXPLORING, "battery": 87.3,
    "position": {"x": 1.23, "y": -0.46, "yaw": 0.0}, "missionDistance": 12.35, "distanceToHome": 4.2,
    "slope": "UP", "trajectory": None, "reason": "", "silentFor": 0.4,
}


class _Stop(Exception):
    """Ends the background task's endless loop after its first round."""


@pytest.fixture
def clock(monkeypatch):
    now = [1000.0]
    monkeypatch.setattr(robot_client_module.time, "monotonic", lambda: now[0])
    return now


@pytest.fixture
def robots():
    return RobotClient("localhost", 9090, ["go2_1", "go2_2"])


@pytest.fixture
def db_path(tmp_path):
    return tmp_path / "data" / "missions.json"


@pytest.fixture
def logger(db_path):
    return MissionLogger(db_path)


def _report(robot, **changes):
    return {**REPORT, "robot": robot, **changes}


def test_a_report_holds_what_the_robot_last_said_and_how_long_ago(robots, clock):
    robots.record_state("go2_1", EXPLORING_MESSAGE)
    robots.record_slope("go2_1", EXPLORING_MESSAGE)
    clock[0] += 0.4

    assert robots.status_reports() == [REPORT]


def test_a_robot_that_never_reported_is_left_out(robots):
    assert robots.status_reports() == []


def test_a_report_follows_the_trajectory_the_robot_is_on(robots, clock):
    robots.record_state("go2_1", EXPLORING_MESSAGE)
    robots.record_trajectory("go2_1", {"status": 1, "current_waypoint": 1, "waypoint_count": 4})

    assert robots.status_reports()[0]["trajectory"] == {
        "status": "RUNNING", "patrol": False, "waypoint": 2, "waypointCount": 4}


def test_a_robot_without_a_pose_has_no_position(robots, clock):
    robots.record_state("go2_1", {"state": 0, "battery_percent": 80.0})

    report = robots.status_reports()[0]
    assert (report["position"], report["missionDistance"], report["distanceToHome"]) == (None, None, None)


def test_a_report_is_one_line_with_every_field():
    line = describe({**REPORT, "trajectory": {"status": "RUNNING", "patrol": True, "waypoint": 2, "waypointCount": 4},
                     "reason": "chute"})

    assert line == ("go2_1 | EXPLORING | battery 87.3 % | x=1.23 y=-0.46 yaw=0.00 rad | travelled 12.35 m"
                    " | home 4.20 m | slope UP | patrol RUNNING 2/4 | reason: chute | last report 0.4 s ago")


def test_a_report_without_a_pose_or_a_battery_says_so():
    line = describe({**REPORT, "battery": None, "position": None, "missionDistance": None})

    assert "battery ? | no pose | travelled ?" in line


def test_reports_go_to_the_running_mission_of_their_robot_only(logger):
    logger.record_status([_report("go2_1")])
    logger.start(["go2_1"])
    logger.record_status([_report("go2_1"), _report("go2_2")])

    samples = logger.debug_log(1)
    assert [sample["robot"] for sample in samples] == ["go2_1"]
    assert {key: value for key, value in samples[0].items() if key != "at"} == REPORT


def test_a_mission_keeps_one_sample_a_round_per_robot_until_each_one_ends(logger):
    logger.start(["go2_1", "go2_2"])
    logger.record_status([_report("go2_1"), _report("go2_2")])
    logger.log("go2_1", RobotState.IDLE)
    logger.record_status([_report("go2_1"), _report("go2_2")])

    assert [sample["robot"] for sample in logger.debug_log(1)] == ["go2_1", "go2_2", "go2_2"]
    assert [sample["robot"] for sample in logger.debug_log(1, "go2_2")] == ["go2_2", "go2_2"]


def test_the_debug_log_of_an_unknown_mission_is_none(logger):
    assert logger.debug_log(1) is None


def test_the_debug_log_survives_a_backend_restart_but_not_its_mission(logger, db_path):
    logger.start(["go2_1"])
    logger.record_status([_report("go2_1")])
    logger.log("go2_1", RobotState.IDLE)

    restarted = MissionLogger(db_path)
    assert len(restarted.debug_log(1)) == 1
    restarted.delete(1)
    assert not (db_path.parent / DEBUG_LOG_FOLDER / f"1{DEBUG_LOG_EXTENSION}").exists()


def test_a_mission_given_the_id_of_a_deleted_one_starts_an_empty_log(logger, db_path):
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.IDLE)
    logger.delete_finished()
    # A log left behind, as by a backend stopped between the two deletions.
    (db_path.parent / DEBUG_LOG_FOLDER).mkdir(exist_ok=True)
    (db_path.parent / DEBUG_LOG_FOLDER / f"1{DEBUG_LOG_EXTENSION}").write_text('{"robot": "go2_1"}\n')

    # TinyDB counts ids from the highest one left once restarted, so the deleted mission's comes back.
    restarted = MissionLogger(db_path)
    assert restarted.start(["go2_1"]) == 1
    assert restarted.debug_log(1) == []


def test_a_line_cut_short_by_a_crash_does_not_lose_the_rest(logger, db_path):
    logger.start(["go2_1"])
    logger.record_status([_report("go2_1")])
    with open(db_path.parent / DEBUG_LOG_FOLDER / f"1{DEBUG_LOG_EXTENSION}", "a", encoding="utf-8") as file:
        file.write('{"robot": "go2_1", "st')

    assert [sample["robot"] for sample in logger.debug_log(1)] == ["go2_1"]


def test_the_debug_log_is_neither_in_the_event_log_nor_in_the_list(logger):
    logger.start(["go2_1"])
    logger.record_status([_report("go2_1")])

    assert "samples" not in logger.mission(1)
    assert logger.missions()[0]["eventCount"] == 0


def test_the_debug_log_route_answers_404_for_an_unknown_mission(client):
    assert client.get("/api/missions/999/debug-log").status_code == NOT_FOUND_CODE


def test_the_debug_log_route_serves_the_samples_of_one_robot_or_all(client):
    extensions.mission_logger.start(["go2_1", "go2_2"])
    extensions.mission_logger.record_status([_report("go2_1"), _report("go2_2")])

    body = client.get("/api/missions/1/debug-log").get_json()
    assert (body["id"], body["periodSec"], len(body["samples"])) == (1, DEBUG_LOG_PERIOD_SEC, 2)
    samples = client.get("/api/missions/1/debug-log?robot=go2_2").get_json()["samples"]
    assert [sample["robot"] for sample in samples] == ["go2_2"]


def test_each_round_logs_a_line_per_robot_and_saves_it_in_the_running_mission(monkeypatch, caplog):
    monkeypatch.setattr(extensions.robot_client, "status_reports", lambda: [_report("go2_1"), _report("go2_2")])
    monkeypatch.setattr(socket_events.socketio, "sleep", lambda seconds: (_ for _ in ()).throw(_Stop()))
    extensions.mission_logger.start(["go2_1"])

    with caplog.at_level(logging.INFO, logger=DEBUG_LOGGER_NAME), pytest.raises(_Stop):
        socket_events.log_fleet_status()

    assert [record.getMessage().split(" | ")[0] for record in caplog.records
            if record.name == DEBUG_LOGGER_NAME] == ["go2_1", "go2_2"]
    assert [sample["robot"] for sample in extensions.mission_logger.debug_log(1)] == ["go2_1"]


def test_each_round_is_sent_live_to_the_pages_of_the_missions_it_was_saved_in(monkeypatch):
    emitted = []
    monkeypatch.setattr(extensions.robot_client, "status_reports", lambda: [_report("go2_1"), _report("go2_2")])
    monkeypatch.setattr(socket_events.socketio, "emit", lambda event, data=None: emitted.append((event, data)))
    monkeypatch.setattr(socket_events.socketio, "sleep", lambda seconds: (_ for _ in ()).throw(_Stop()))
    mission_id = extensions.mission_logger.start(["go2_1"])

    with pytest.raises(_Stop):
        socket_events.log_fleet_status()

    [(event, rounds)] = [item for item in emitted if item[0] == SocketEvent.DEBUG_LOG_UPDATE]
    assert [(entry["missionId"], [sample["robot"] for sample in entry["samples"]]) for entry in rounds] == [
        (mission_id, ["go2_1"])]


def test_no_round_is_sent_while_no_mission_runs(monkeypatch):
    emitted = []
    monkeypatch.setattr(extensions.robot_client, "status_reports", lambda: [_report("go2_1")])
    monkeypatch.setattr(socket_events.socketio, "emit", lambda event, data=None: emitted.append(event))
    monkeypatch.setattr(socket_events.socketio, "sleep", lambda seconds: (_ for _ in ()).throw(_Stop()))

    with pytest.raises(_Stop):
        socket_events.log_fleet_status()

    assert SocketEvent.DEBUG_LOG_UPDATE not in emitted


def test_a_failed_round_does_not_end_the_log(monkeypatch):
    rounds = []

    def reports():
        rounds.append(None)
        raise RuntimeError("rosbridge went away")

    def sleep(seconds):
        if len(rounds) == 2:
            raise _Stop()

    monkeypatch.setattr(extensions.robot_client, "status_reports", reports)
    monkeypatch.setattr(socket_events.socketio, "sleep", sleep)

    with pytest.raises(_Stop):
        socket_events.log_fleet_status()
    assert len(rounds) == 2
