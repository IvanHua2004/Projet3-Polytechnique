from datetime import datetime

import pytest

import mission_logger as mission_logger_module
from constants.mission_record_status import MissionRecordStatus
from constants.robot_state import RobotState
from mission_logger import MissionLogger

MAP = {"image": "data:image/png;base64,iVBORw0KGgo=", "width": 2, "height": 1, "resolution": 0.05,
       "origin": {"x": -6.1, "y": -5.1}}
OLDER_MAP = {**MAP, "width": 1}
NEWER_MAP = {**MAP, "width": 3}
HAZARD = {"id": "go2_1:hazard:1", "category": "hazard", "x": 1.0, "y": 2.0, "confidence": 0.9,
          "detectedBy": "go2_1"}
CRATE = {"id": "go2_1:crate:2", "category": "crate", "x": -3.0, "y": 0.5, "confidence": 0.7,
         "detectedBy": "go2_1, go2_2"}
PILLAR_OF_GO2_2 = {"id": "go2_2:pillar:1", "category": "pillar", "x": 4.0, "y": -1.0, "confidence": 0.8,
                   "detectedBy": "go2_2"}


@pytest.fixture
def db_path(tmp_path):
    return tmp_path / "data" / "missions.json"


@pytest.fixture
def logger(db_path):
    return MissionLogger(db_path)


@pytest.fixture
def clock(monkeypatch):
    now = [1000.0]
    monkeypatch.setattr(mission_logger_module.time, "monotonic", lambda: now[0])
    return now


def run_mission(logger, clock, robots, duration, distance=None):
    logger.start(robots)
    clock[0] += duration
    for robot in robots:
        logger.log(robot, RobotState.IDLE, distance)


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


def test_a_robot_dropped_while_offline_leaves_the_mission_interrupted(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.EXPLORING)
    logger.log("go2_2", RobotState.EXPLORING)
    logger.log("go2_2", RobotState.OFFLINE)
    logger.log("go2_1", RobotState.IDLE)

    assert logger.running_robots() == {"go2_2"}
    assert logger.drop("go2_2")
    assert logger.running_robots() == set()
    assert logger.mission(1)["status"] == MissionRecordStatus.INTERRUPTED


def test_dropping_a_robot_outside_any_mission_does_nothing(logger):
    logger.start(["go2_1"])

    assert not logger.drop("go2_2")
    assert logger.running_robots() == {"go2_1"}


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


def test_a_mission_does_not_save_a_map_from_before_it_started(logger):
    logger.start(["go2_1"])
    logger.update_map(MAP)
    logger.log("go2_1", RobotState.IDLE)
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.IDLE)

    assert logger.mission_map(2) is None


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

    assert set(logger.mission(1)) == {
        "id", "startedAt", "kind", "events", "distances", "duration", "robots", "status", "semanticObjects"}
    assert set(logger.missions()[0]) == {
        "id", "startedAt", "kind", "eventCount", "distance", "duration", "robots", "status"}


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


def test_a_mission_saves_the_distance_each_robot_reports_when_it_ends(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.EXPLORING, 3.0)
    logger.log("go2_1", RobotState.IDLE, 12.346)
    logger.log("go2_2", RobotState.ERROR, 7.5)

    assert logger.mission(1)["distances"] == {"go2_1": 12.35, "go2_2": 7.5}
    assert logger.missions()[0]["distance"] == 19.85


def test_a_mission_still_running_has_no_distance_yet(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.IDLE, 4.0)

    assert logger.mission(1)["distances"] == {}
    assert logger.missions()[0]["distance"] is None


def test_a_robot_that_reports_no_distance_is_left_out(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.IDLE)
    logger.log("go2_2", RobotState.IDLE, 2.0)

    assert logger.mission(1)["distances"] == {"go2_2": 2.0}
    assert logger.missions()[0]["distance"] == 2.0


def test_each_mission_keeps_its_own_distances(logger):
    for distance in (5.0, 1.0):
        logger.start(["go2_1"])
        logger.log("go2_1", RobotState.IDLE, distance)

    assert [mission["distance"] for mission in logger.missions()] == [1.0, 5.0]


def test_saved_distances_survive_a_backend_restart(logger, db_path):
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.IDLE, 6.25)

    assert MissionLogger(db_path).mission(1)["distances"] == {"go2_1": 6.25}


def test_a_mission_keeps_the_robots_that_accepted_it(logger):
    logger.start(["go2_2", "go2_1"])

    assert logger.mission(1)["robots"] == ["go2_1", "go2_2"]
    assert logger.missions()[0]["robots"] == ["go2_1", "go2_2"]


def test_a_mission_recorded_before_robots_were_kept_lists_those_of_its_events(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_2", RobotState.EXPLORING)
    logger._missions.update({"robots": []}, doc_ids=[1])

    assert logger.mission(1)["robots"] == ["go2_2"]


def test_a_mission_saves_its_duration_when_its_last_robot_ends_it(logger, clock):
    logger.start(["go2_1", "go2_2"])
    clock[0] += 40
    logger.log("go2_1", RobotState.IDLE)
    clock[0] += 25.4
    logger.log("go2_2", RobotState.IDLE)

    assert logger.mission(1)["duration"] == 65
    assert logger.missions()[0]["duration"] == 65


def test_a_mission_still_running_has_no_duration_yet(logger, clock):
    logger.start(["go2_1"])
    clock[0] += 40

    assert logger.mission(1)["duration"] is None
    assert logger.missions()[0]["duration"] is None


def test_missions_sort_by_each_attribute_in_both_orders(logger, clock):
    run_mission(logger, clock, ["go2_1"], 30, 5.0)
    run_mission(logger, clock, ["go2_1", "go2_2"], 10, 3.0)
    run_mission(logger, clock, ["go2_2"], 20, 4.0)

    def ids(sort, descending):
        return [mission["id"] for mission in logger.missions(sort=sort, descending=descending)]

    assert ids("date", True) == [3, 2, 1]
    assert ids("date", False) == [1, 2, 3]
    assert ids("duration", True) == [1, 3, 2]
    assert ids("duration", False) == [2, 3, 1]
    assert ids("distance", True) == [2, 1, 3]
    assert ids("distance", False) == [3, 1, 2]
    assert ids("robots", True) == [2, 3, 1]
    assert ids("robots", False) == [1, 3, 2]


def test_missions_without_the_sorted_attribute_come_last_in_both_orders(logger, clock):
    run_mission(logger, clock, ["go2_1"], 30, 5.0)
    logger.start(["go2_1"])
    run_mission(logger, clock, ["go2_1"], 10, 1.0)

    assert [mission["id"] for mission in logger.missions(sort="duration", descending=True)] == [1, 3, 2]
    assert [mission["id"] for mission in logger.missions(sort="distance", descending=False)] == [3, 1, 2]


def test_the_limit_applies_after_the_sort(logger, clock):
    run_mission(logger, clock, ["go2_1"], 30)
    run_mission(logger, clock, ["go2_1"], 10)
    run_mission(logger, clock, ["go2_1"], 20)

    assert [mission["id"] for mission in logger.missions(2, "duration", True)] == [1, 3]


def statuses(logger):
    return {mission["id"]: mission["status"] for mission in logger.missions()}


def test_a_mission_is_starting_until_one_of_its_robots_gets_going(logger):
    logger.start(["go2_1", "go2_2"])

    assert statuses(logger) == {1: MissionRecordStatus.STARTING}

    logger.log("go2_1", RobotState.STARTING)
    logger.log("go2_2", RobotState.STARTING)

    assert logger.mission(1)["status"] == MissionRecordStatus.STARTING

    logger.log("go2_2", RobotState.EXPLORING)

    assert logger.mission(1)["status"] == MissionRecordStatus.IN_PROGRESS


def test_a_mission_is_in_progress_until_its_last_robot_ends_it(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_2", RobotState.EXPLORING)
    logger.log("go2_1", RobotState.IDLE)

    assert statuses(logger) == {1: MissionRecordStatus.IN_PROGRESS}
    assert logger.mission(1)["status"] == MissionRecordStatus.IN_PROGRESS

    logger.log("go2_2", RobotState.IDLE)

    assert statuses(logger) == {1: MissionRecordStatus.FINISHED}


def test_a_mission_a_robot_left_in_error_has_failed(logger):
    logger.start(["go2_1", "go2_2"])
    logger.log("go2_1", RobotState.ERROR)
    logger.log("go2_2", RobotState.IDLE)

    assert logger.mission(1)["status"] == MissionRecordStatus.FAILED


def test_a_mission_never_ended_is_interrupted_once_another_starts(logger):
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.EXPLORING)
    logger.start(["go2_1"])

    assert statuses(logger) == {1: MissionRecordStatus.INTERRUPTED, 2: MissionRecordStatus.STARTING}


def test_a_mission_left_open_is_interrupted_after_a_restart(logger, db_path):
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.EXPLORING)

    assert MissionLogger(db_path).mission(1)["status"] == MissionRecordStatus.INTERRUPTED


def test_log_says_whether_the_event_went_into_a_mission(logger):
    assert logger.log("go2_1", RobotState.IDLE) is False

    logger.start(["go2_1"])

    assert logger.log("go2_2", RobotState.EXPLORING) is False
    assert logger.log("go2_1", RobotState.EXPLORING) is True
    assert logger.log("go2_1", RobotState.IDLE) is True
    assert logger.log("go2_1", RobotState.EXPLORING) is False


def test_missions_started_on_different_robots_run_side_by_side(logger):
    logger.start(["go2_1"])
    logger.start(["go2_2"])
    logger.log("go2_1", RobotState.EXPLORING)
    logger.log("go2_2", RobotState.EXPLORING)
    logger.log("go2_1", RobotState.IDLE)
    logger.log("go2_2", RobotState.IDLE)

    assert [event["event"] for event in logger.mission(1)["events"]] == ["EXPLORING", "IDLE"]
    assert [event["event"] for event in logger.mission(2)["events"]] == ["EXPLORING", "IDLE"]


def test_trajectories_recorded_before_are_not_missions(logger):
    logger._missions.insert({"started_at": "2026-11-24T10:00:00+00:00", "kind": "TRAJECTORY",
                             "robots": ["go2_1"], "events": []})
    logger.start(["go2_1"])

    assert [mission["id"] for mission in logger.missions()] == [2]
    assert logger.count() == 1
    assert logger.mission(1) is None


def test_a_mission_started_alongside_another_only_takes_its_own_robots_states(logger, monkeypatch):
    monkeypatch.setattr(mission_logger_module.time, "monotonic", lambda: 10.0)
    logger.log("go2_1", RobotState.NAVIGATING)
    logger.log("go2_2", RobotState.NAVIGATING)
    logger.start(["go2_1"], since=5.0)
    logger.start(["go2_2"], since=5.0)

    assert [(event["robot"], event["event"]) for event in logger.mission(1)["events"]] == [("go2_1", "NAVIGATING")]
    assert [(event["robot"], event["event"]) for event in logger.mission(2)["events"]] == [("go2_2", "NAVIGATING")]


def test_a_robot_started_again_leaves_its_previous_mission(logger):
    logger.start(["go2_1", "go2_2"])
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.IDLE)
    logger.log("go2_2", RobotState.IDLE)

    assert [(event["robot"], event["event"]) for event in logger.mission(1)["events"]] == [("go2_2", "IDLE")]
    assert [(event["robot"], event["event"]) for event in logger.mission(2)["events"]] == [("go2_1", "IDLE")]


def test_a_mission_saves_the_last_semantic_objects_it_got_before_it_ended(logger):
    logger.start(["go2_1"])
    logger.update_semantic_objects([HAZARD])
    logger.update_semantic_objects([HAZARD, CRATE])
    logger.log("go2_1", RobotState.IDLE)
    logger.update_semantic_objects([])

    assert logger.mission(1)["semanticObjects"] == [HAZARD, CRATE]


def test_a_mission_saves_only_what_its_own_robots_found(logger):
    logger.start(["go2_1"])
    logger.update_semantic_objects([HAZARD, PILLAR_OF_GO2_2])
    logger.log("go2_1", RobotState.IDLE)

    assert logger.mission(1)["semanticObjects"] == [HAZARD]


def test_a_mission_still_running_has_no_semantic_objects_yet(logger):
    logger.start(["go2_1"])
    logger.update_semantic_objects([HAZARD])

    assert logger.mission(1)["semanticObjects"] == []


def test_a_mission_does_not_save_semantic_objects_from_before_it_started(logger):
    logger.update_semantic_objects([HAZARD])
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.IDLE)

    assert logger.mission(1)["semanticObjects"] == []


def test_saved_semantic_objects_survive_a_backend_restart(logger, db_path):
    logger.start(["go2_1"])
    logger.update_semantic_objects([CRATE])
    logger.log("go2_1", RobotState.IDLE)

    assert MissionLogger(db_path).mission(1)["semanticObjects"] == [CRATE]
