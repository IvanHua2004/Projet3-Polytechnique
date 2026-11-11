from datetime import datetime

import pytest

from constants.robot_state import RobotState
from mission_logger import MissionLogger

MAP = {"image": "data:image/png;base64,iVBORw0KGgo=", "width": 2, "height": 1, "resolution": 0.05,
       "origin": {"x": -6.1, "y": -5.1}}
OLDER_MAP = {**MAP, "width": 1}
NEWER_MAP = {**MAP, "width": 3}


@pytest.fixture
def db_path(tmp_path):
    return tmp_path / "data" / "missions.json"


@pytest.fixture
def logger(db_path):
    return MissionLogger(db_path)


def test_an_event_outside_a_mission_is_not_stored(logger):
    logger.log("go2_1", RobotState.IDLE)
    logger.start(["go2_1"])

    assert logger.mission(1)["events"] == []


def test_events_are_stored_in_order_under_their_mission(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.STARTING)
    logger.log("go2_2", RobotState.EXPLORING)
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.RETURNING)

    assert [(event["robot"], event["event"]) for event in logger.mission(1)["events"]] == [
        ("go2_1", "STARTING"), ("go2_2", "EXPLORING")]
    assert [(event["robot"], event["event"]) for event in logger.mission(2)["events"]] == [
        ("go2_1", "RETURNING")]


def test_dates_carry_their_utc_offset(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.IDLE)

    mission = logger.mission(1)
    assert datetime.fromisoformat(mission["startedAt"]).utcoffset() is not None
    assert datetime.fromisoformat(mission["events"][0]["at"]).utcoffset() is not None


def test_missions_summarise_the_most_recent_first(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.EXPLORING)
    logger.start(["go2_1", "go2_2"])

    missions = logger.missions()
    assert [(mission["id"], mission["eventCount"]) for mission in missions] == [(2, 0), (1, 1)]
    assert "events" not in missions[0]
    assert [mission["id"] for mission in logger.missions(limit=1)] == [2]
    assert logger.count() == 2


def test_an_unknown_mission_is_none(logger):
    assert logger.mission(999) is None


def test_missions_survive_a_backend_restart(logger, db_path):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.EXPLORING)

    restarted = MissionLogger(db_path)
    assert restarted.mission(1)["events"][0]["event"] == "EXPLORING"

    restarted.start(["go2_1"])
    assert [mission["id"] for mission in restarted.missions()] == [2, 1]


def test_a_mission_left_open_stays_closed_after_a_restart(logger, db_path):
    logger.start(["go2_1", "go2_2"])

    restarted = MissionLogger(db_path)
    restarted.log("go2_1", RobotState.EXPLORING)

    assert restarted.mission(1)["events"] == []


def test_a_mission_closes_when_its_only_robot_ends_it_on_its_own(logger):
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.EXPLORING)
    logger.log("go2_1", RobotState.IDLE)
    logger.log("go2_1", RobotState.IDENTIFYING)

    assert [event["event"] for event in logger.mission(1)["events"]] == ["EXPLORING", "IDLE"]


def test_a_mission_stays_open_until_its_last_robot_is_done(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.EXPLORING)
    logger.log("go2_2", RobotState.EXPLORING)
    logger.log("go2_1", RobotState.IDLE)
    logger.log("go2_1", RobotState.OFFLINE)
    logger.log("go2_2", RobotState.IDLE)
    logger.log("go2_2", RobotState.IDENTIFYING)

    assert [(event["robot"], event["event"]) for event in logger.mission(1)["events"]] == [
        ("go2_1", "EXPLORING"), ("go2_2", "EXPLORING"), ("go2_1", "IDLE"), ("go2_2", "IDLE")]


def test_a_robot_in_error_has_left_the_mission(logger):
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.ERROR)
    logger.log("go2_1", RobotState.IDLE)

    assert [event["event"] for event in logger.mission(1)["events"]] == ["ERROR"]


def test_a_robot_going_offline_does_not_end_the_mission(logger):
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.OFFLINE)
    logger.log("go2_1", RobotState.EXPLORING)

    assert [event["event"] for event in logger.mission(1)["events"]] == ["OFFLINE", "EXPLORING"]


def test_a_robot_outside_the_mission_is_ignored(logger):
    logger.start(["go2_1"])
    logger.log("go2_2", RobotState.OFFLINE)
    logger.log("go2_2", RobotState.IDLE)
    logger.log("go2_1", RobotState.EXPLORING)

    assert [(event["robot"], event["event"]) for event in logger.mission(1)["events"]] == [("go2_1", "EXPLORING")]


def test_a_mission_saves_the_last_map_it_got_before_it_ended(logger):
    logger.update_map(OLDER_MAP)
    logger.start(["go2_1"])
    logger.update_map(MAP)
    logger.log("go2_1", RobotState.IDLE)
    logger.update_map(NEWER_MAP)

    assert logger.mission_map(1) == MAP


def test_a_mission_still_running_has_no_map_yet(logger):
    logger.start(["go2_1", "go2_2"])
    logger.update_map(MAP)
    logger.log("go2_1", RobotState.IDLE)

    assert logger.mission_map(1) is None


def test_a_mission_over_before_the_first_map_has_none(logger):
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.ERROR)

    assert logger.mission_map(1) is None
    assert logger.mission_map(999) is None


def test_each_mission_keeps_its_own_map(logger):
    for mission_map in (MAP, NEWER_MAP):
        logger.start(["go2_1"])
        logger.update_map(mission_map)
        logger.log("go2_1", RobotState.IDLE)

    assert (logger.mission_map(1), logger.mission_map(2)) == (MAP, NEWER_MAP)


def test_the_map_is_neither_in_the_log_nor_in_the_list(logger):
    logger.start(["go2_1"])
    logger.update_map(MAP)
    logger.log("go2_1", RobotState.IDLE)

    assert set(logger.mission(1)) == {"id", "startedAt", "events"}
    assert set(logger.missions()[0]) == {"id", "startedAt", "eventCount"}


def test_a_saved_map_survives_a_backend_restart(logger, db_path):
    logger.start(["go2_1"])
    logger.update_map(MAP)
    logger.log("go2_1", RobotState.IDLE)

    assert MissionLogger(db_path).mission_map(1) == MAP


def _telemetry(logger, mission_id=1):
    return [(sample["robot"], sample["battery"], sample["distance"])
            for sample in logger.documents()[mission_id - 1]["telemetry"]]


def test_a_robot_is_sampled_when_first_tracked_and_when_it_ends_with_the_distance_it_covered(logger):
    logger.start(["go2_1"])
    logger.track("go2_1", 100.0, (0.0, 0.0))
    logger.track("go2_1", 99.0, (3.0, 4.0))
    logger.track("go2_1", 98.0, (3.0, 5.0))
    logger.log("go2_1", RobotState.IDLE)

    assert _telemetry(logger) == [("go2_1", 100.0, 0.0), ("go2_1", 98.0, 6.0)]


def test_a_robot_is_sampled_again_once_the_period_has_passed(logger, monkeypatch):
    monkeypatch.setattr("mission_logger.TELEMETRY_PERIOD_SEC", 0.0)
    logger.start(["go2_1"])
    logger.track("go2_1", 100.0, (0.0, 0.0))
    logger.track("go2_1", 99.0, (1.0, 0.0))

    assert _telemetry(logger) == [("go2_1", 100.0, 0.0), ("go2_1", 99.0, 1.0)]


def test_the_jitter_of_a_robot_standing_still_is_not_counted_as_distance(logger):
    logger.start(["go2_1"])
    logger.track("go2_1", 100.0, (0.0, 0.0))
    for _ in range(10):
        logger.track("go2_1", 100.0, (0.01, 0.0))
        logger.track("go2_1", 100.0, (0.0, 0.0))
    logger.log("go2_1", RobotState.IDLE)

    assert _telemetry(logger)[-1] == ("go2_1", 100.0, 0.0)


def test_a_robot_without_a_pose_keeps_its_distance(logger):
    logger.start(["go2_1"])
    logger.track("go2_1", 100.0, (0.0, 0.0))
    logger.track("go2_1", 99.0, None)
    logger.track("go2_1", 98.0, (2.0, 0.0))
    logger.log("go2_1", RobotState.IDLE)

    assert _telemetry(logger)[-1] == ("go2_1", 98.0, 2.0)


def test_tracking_outside_a_mission_or_of_another_robot_stores_nothing(logger):
    logger.track("go2_1", 100.0, (0.0, 0.0))
    logger.start(["go2_1"])
    logger.track("go2_2", 100.0, (0.0, 0.0))
    logger.log("go2_1", RobotState.IDLE)
    logger.track("go2_1", 90.0, (5.0, 0.0))

    assert _telemetry(logger) == []


def test_a_new_mission_counts_its_distance_from_zero(logger):
    logger.start(["go2_1"])
    logger.track("go2_1", 100.0, (0.0, 0.0))
    logger.track("go2_1", 99.0, (5.0, 0.0))
    logger.log("go2_1", RobotState.IDLE)
    logger.start(["go2_1"])
    logger.track("go2_1", 99.0, (5.0, 0.0))
    logger.track("go2_1", 98.0, (5.0, 1.0))
    logger.log("go2_1", RobotState.IDLE)

    assert _telemetry(logger, 2) == [("go2_1", 99.0, 0.0), ("go2_1", 98.0, 1.0)]
