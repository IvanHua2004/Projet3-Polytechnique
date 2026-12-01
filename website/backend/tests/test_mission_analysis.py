import pytest

from map_image import map_update
from mission_analysis import analyse

GRID = {
    "info": {"width": 4, "height": 1, "resolution": 0.5, "origin": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}}},
    # One unknown cell, two free, one occupied.
    "data": [-1, 0, 0, 100],
}


def _event(robot, state, time):
    return {"robot": robot, "event": state, "at": f"2026-11-04T15:{time}+00:00"}


def _sample(robot, battery, distance):
    return {"robot": robot, "at": "2026-11-04T15:00:00+00:00", "battery": battery, "distance": distance}


def _mission(events, **fields):
    return {"id": 1, "started_at": "2026-11-04T15:00:00+00:00", "events": events, **fields}


DONE = [_event("go2_1", "EXPLORING", "00:00"), _event("go2_1", "IDLE", "10:30")]


def test_a_mission_lasts_from_its_start_to_its_last_event():
    assert analyse([_mission(DONE)])[0]["durationSec"] == 630


def test_a_mission_lists_its_robots_in_the_order_they_started():
    events = [_event("go2_2", "EXPLORING", "00:00"), _event("go2_1", "EXPLORING", "00:01"),
              _event("go2_1", "ERROR", "05:00"), _event("go2_2", "IDLE", "06:00")]

    assert analyse([_mission(events)])[0]["robots"] == ["go2_2", "go2_1"]


@pytest.mark.parametrize("events", [
    [],
    [_event("go2_1", "EXPLORING", "00:00")],
    [_event("go2_1", "EXPLORING", "00:00"), _event("go2_1", "OFFLINE", "05:00")],
    [_event("go2_1", "IDLE", "05:00"), _event("go2_2", "RETURNING", "06:00")],
])
def test_a_mission_a_robot_has_not_ended_is_left_out(events):
    assert analyse([_mission(events)]) == []


def test_the_explored_area_counts_the_free_and_occupied_cells_of_the_saved_map():
    assert analyse([_mission(DONE, map=map_update(GRID))])[0]["exploredAreaM2"] == 0.75


def test_a_mission_without_a_map_or_telemetry_has_no_area_distance_or_battery():
    figures = analyse([_mission(DONE)])[0]

    assert figures["exploredAreaM2"] is None
    assert figures["distanceM"] is None
    assert figures["batteryUsed"] is None
    assert figures["batteryCurve"] == []


def test_the_distance_is_the_sum_of_the_robots_and_the_battery_used_their_mean():
    telemetry = [_sample("go2_1", 100.0, 0.0), _sample("go2_2", 90.0, 0.0),
                 _sample("go2_1", 96.0, 10.0), _sample("go2_2", 88.0, 4.5)]

    figures = analyse([_mission(DONE, telemetry=telemetry)])[0]

    assert figures["distanceM"] == 14.5
    assert figures["batteryUsed"] == 3.0


def test_the_battery_curve_is_the_mean_battery_against_the_distance_covered_together():
    telemetry = [_sample("go2_1", 100.0, 0.0), _sample("go2_2", 90.0, 0.0),
                 _sample("go2_1", 96.0, 10.0), _sample("go2_2", 88.0, 4.5)]

    assert analyse([_mission(DONE, telemetry=telemetry)])[0]["batteryCurve"] == [
        {"distance": 0.0, "battery": 95.0}, {"distance": 10.0, "battery": 93.0}, {"distance": 14.5, "battery": 92.0}]


def test_the_battery_curve_keeps_one_point_per_distance():
    telemetry = [_sample("go2_1", 100.0, 0.0), _sample("go2_1", 99.0, 0.0), _sample("go2_1", 98.0, 2.0)]

    assert analyse([_mission(DONE, telemetry=telemetry)])[0]["batteryCurve"] == [
        {"distance": 0.0, "battery": 99.0}, {"distance": 2.0, "battery": 98.0}]
