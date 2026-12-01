import threading

import extensions
from constants.http_status import (
    BAD_REQUEST_CODE,
    MISSION_REFUSED_CODE,
    NOT_FOUND_CODE,
    NOT_IMPLEMENTED_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import DEFAULT_ALGORITHM_ID
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
import socket_events
from map_image import map_update
from socket_events import emit_map_update, emit_state_update

ROBOTS = {"robots": ["go2_1"]}
GRID = {
    "info": {"width": 2, "height": 1, "resolution": 0.05, "origin": {"position": {"x": -6.1, "y": -5.1, "z": 0.0}}},
    "data": [0, 100],
}


def test_unimplemented_route_is_registered(client):
    assert client.post("/api/missions/save").status_code == NOT_IMPLEMENTED_CODE


def test_list_missions_is_empty_before_the_first_mission(client):
    response = client.get("/api/missions")

    assert response.status_code == 200, response.status_code
    assert response.get_json() == {"missions": [], "total": 0}


def test_list_missions_returns_the_most_recent_first_up_to_the_limit(client):
    for _ in range(3):
        extensions.mission_logger.start(["go2_1"])

    body = client.get("/api/missions?limit=2").get_json()

    assert [mission["id"] for mission in body["missions"]] == [3, 2]
    assert body["total"] == 3


def test_list_missions_without_a_limit_returns_them_all(client):
    for _ in range(3):
        extensions.mission_logger.start(["go2_1"])

    assert [mission["id"] for mission in client.get("/api/missions").get_json()["missions"]] == [3, 2, 1]


def test_list_missions_refuses_a_limit_that_is_not_a_positive_integer(client):
    for limit in ("0", "-5", "abc", ""):
        response = client.get(f"/api/missions?limit={limit}")

        assert response.status_code == BAD_REQUEST_CODE, limit


def test_list_missions_paginates_results_with_page_and_limit(client):
    for _ in range(5):
        extensions.mission_logger.start(["go2_1"])

    page1 = client.get("/api/missions?limit=2&page=1").get_json()
    page2 = client.get("/api/missions?limit=2&page=2").get_json()
    page3 = client.get("/api/missions?limit=2&page=3").get_json()

    assert [mission["id"] for mission in page1["missions"]] == [5, 4]
    assert [mission["id"] for mission in page2["missions"]] == [3, 2]
    assert [mission["id"] for mission in page3["missions"]] == [1]
    assert page2["total"] == 5


def test_list_missions_refuses_a_page_that_is_not_a_positive_integer(client):
    for page in ("0", "-1", "abc", ""):
        response = client.get(f"/api/missions?limit=2&page={page}")

        assert response.status_code == BAD_REQUEST_CODE, page


def test_list_missions_sorts_by_the_attribute_and_order_asked(client):
    for distance in (5.0, 1.0, 3.0):
        extensions.mission_logger.start(["go2_1"])
        extensions.mission_logger.log("go2_1", RobotState.IDLE, distance)

    def ids(query):
        return [mission["id"] for mission in client.get(f"/api/missions?{query}").get_json()["missions"]]

    assert ids("sort=distance") == [1, 3, 2]
    assert ids("sort=distance&order=asc") == [2, 3, 1]
    assert ids("sort=distance&order=asc&limit=1") == [2]
    assert ids("order=asc") == [1, 2, 3]


def test_list_missions_refuses_an_unknown_sort_or_order(client):
    assert client.get("/api/missions?sort=colour").status_code == BAD_REQUEST_CODE
    assert client.get("/api/missions?order=sideways").status_code == BAD_REQUEST_CODE


def test_mission_logs_of_an_unknown_mission_answers_404(client):
    assert client.get("/api/missions/999/logs").status_code == NOT_FOUND_CODE


def test_a_mission_is_recorded_from_start_to_stop(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    monkeypatch.setattr(extensions.robot_client, "stop_mission", lambda robot_id: (True, "ok"))

    emit_state_update("go2_1", RobotState.IDLE)
    client.post("/api/mission/start", json=ROBOTS)
    emit_state_update("go2_1", RobotState.EXPLORING)
    client.post("/api/mission/stop", json=ROBOTS)
    emit_state_update("go2_1", RobotState.IDLE)

    missions = client.get("/api/missions").get_json()["missions"]
    assert [(mission["id"], mission["eventCount"]) for mission in missions] == [(1, 2)]
    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [(event["robot"], event["event"]) for event in events] == [("go2_1", "EXPLORING"), ("go2_1", "IDLE")]


def test_a_mission_the_robot_ends_on_its_own_stops_recording(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    client.post("/api/mission/start", json=ROBOTS)
    emit_state_update("go2_1", RobotState.EXPLORING)
    emit_state_update("go2_1", RobotState.IDLE)
    emit_state_update("go2_1", RobotState.IDENTIFYING)

    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["event"] for event in events] == ["EXPLORING", "IDLE"]


def test_idle_repeated_before_the_robot_leaves_it_does_not_end_the_mission(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    monkeypatch.setitem(extensions.robot_client._status, "go2_1", {"state": RobotState.IDLE, "battery": None})

    def robot_reports(message):
        state = extensions.robot_client.record_state("go2_1", message)
        if state is not None:
            emit_state_update("go2_1", state)

    # The robot accepts the start while still IDLE, and repeats its state until it leaves it.
    client.post("/api/mission/start", json=ROBOTS)
    robot_reports({"state": 0})
    robot_reports({"state": 1})
    robot_reports({"state": 0})

    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["event"] for event in events] == ["EXPLORING", "IDLE"]


def test_a_robot_that_refused_the_start_does_not_hold_the_mission_open(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission",
                        lambda robot_id, algorithm_id: (robot_id == "go2_1", "ok"))

    client.post("/api/mission/start", json={"robots": ["go2_1", "go2_2"]})
    emit_state_update("go2_1", RobotState.IDLE)
    emit_state_update("go2_1", RobotState.IDENTIFYING)

    assert client.get("/api/missions").get_json()["missions"][0]["eventCount"] == 1


def test_a_stop_the_robot_does_not_obey_keeps_recording(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    monkeypatch.setattr(extensions.robot_client, "stop_mission", lambda robot_id: (True, "forwarded"))

    client.post("/api/mission/start", json=ROBOTS)
    client.post("/api/mission/stop", json=ROBOTS)
    emit_state_update("go2_1", RobotState.EXPLORING)

    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["event"] for event in events] == ["EXPLORING"]


def test_a_refused_start_records_no_mission(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission",
                        lambda robot_id, algorithm_id: (False, "A mission is already running"))

    client.post("/api/mission/start", json=ROBOTS)

    assert client.get("/api/missions").get_json()["total"] == 0


def test_list_robots_returns_every_configured_robot_offline_until_it_reports(client):
    response = client.get("/api/robots")

    assert response.status_code == 200, response.status_code
    assert response.get_json() == {
        "robots": [{"id": robot_id, "state": "OFFLINE", "battery": None, "distanceToHome": None}
                   for robot_id in extensions.robot_client.robot_ids]}


def test_mission_start_without_a_robot_answers_503(client):
    response = client.post("/api/mission/start", json=ROBOTS)

    assert response.status_code == ROBOT_UNAVAILABLE_CODE, response.status_code
    assert response.get_json()["results"]["go2_1"]["message"]


def test_mission_stop_without_a_robot_answers_503(client):
    response = client.post("/api/mission/stop", json=ROBOTS)

    assert response.status_code == ROBOT_UNAVAILABLE_CODE, response.status_code


def test_mission_start_on_an_unknown_robot_answers_409(client):
    response = client.post("/api/mission/start", json={"robots": ["alpha-01"]})

    assert response.status_code == MISSION_REFUSED_CODE, response.status_code
    assert "Robot inconnu" in response.get_json()["results"]["alpha-01"]["message"]


def test_mission_start_accepted_returns_the_algorithm_id(client, monkeypatch):
    sent = {}

    def accept(robot_id, algorithm_id):
        sent[robot_id] = algorithm_id
        return True, "accepted"

    monkeypatch.setattr(extensions.robot_client, "start_mission", accept)
    response = client.post("/api/mission/start", json=ROBOTS)

    assert response.status_code == 200, response.status_code
    assert response.get_json()["algorithmId"] == DEFAULT_ALGORITHM_ID
    assert sent == {"go2_1": DEFAULT_ALGORITHM_ID}


def test_mission_start_returns_the_id_of_the_mission_it_recorded(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    first = client.post("/api/mission/start", json=ROBOTS).get_json()["missionId"]
    emit_state_update("go2_1", RobotState.EXPLORING)
    emit_state_update("go2_1", RobotState.IDLE)
    second = client.post("/api/mission/start", json=ROBOTS).get_json()["missionId"]

    assert (first, second) == (1, 2)
    assert client.get(f"/api/missions/{second}/logs").status_code == 200


def test_the_dashboard_is_told_when_a_mission_starts_or_records_an_event(client, monkeypatch):
    sent = []
    monkeypatch.setattr(socket_events.socketio, "emit", lambda event, *args, **kwargs: sent.append(event))
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    emit_state_update("go2_1", RobotState.IDLE)
    assert SocketEvent.MISSIONS_UPDATE not in sent

    client.post("/api/mission/start", json=ROBOTS)
    assert sent.count(SocketEvent.MISSIONS_UPDATE) == 1

    emit_state_update("go2_1", RobotState.EXPLORING)
    emit_state_update("go2_1", RobotState.IDLE)
    assert sent.count(SocketEvent.MISSIONS_UPDATE) == 3


def test_a_refused_mission_start_returns_no_mission_id(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (False, "busy"))

    assert client.post("/api/mission/start", json=ROBOTS).get_json()["missionId"] is None


def test_mission_start_refused_answers_409_with_the_reason(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission",
                        lambda robot_id, algorithm_id: (False, "A mission is already running"))
    response = client.post("/api/mission/start", json=ROBOTS)

    assert response.status_code == MISSION_REFUSED_CODE, response.status_code
    assert response.get_json()["results"]["go2_1"]["message"] == "A mission is already running"


def test_mission_start_answers_200_when_one_robot_accepts(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "_call", lambda service, request, timeout: (True, "ok"))
    response = client.post("/api/mission/start", json={"robots": ["go2_1", "alpha-01"]})

    results = response.get_json()["results"]
    assert response.status_code == 200, response.status_code
    assert results["go2_1"]["accepted"] is True
    assert results["alpha-01"]["accepted"] is False


def test_mission_start_waits_for_every_robot_at_once(client, monkeypatch):
    both_waiting = threading.Barrier(2, timeout=5)

    def start(robot_id, algorithm_id):
        both_waiting.wait()
        return True, "started"

    monkeypatch.setattr(extensions.robot_client, "start_mission", start)
    response = client.post("/api/mission/start", json={"robots": ["go2_1", "go2_2"]})

    assert response.status_code == 200, response.status_code


def test_mission_stop_without_robots_stops_every_known_robot(client, monkeypatch):
    stopped = []

    def stop(robot_id):
        stopped.append(robot_id)
        return True, "Mission stopped"

    monkeypatch.setattr(extensions.robot_client, "stop_mission", stop)
    response = client.post("/api/mission/stop", json={"robots": []})

    assert response.status_code == 200, response.status_code
    assert stopped == extensions.robot_client.robot_ids


def test_mission_stop_accepted(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "stop_mission",
                        lambda robot_id: (True, "Mission stopped"))
    response = client.post("/api/mission/stop", json=ROBOTS)

    assert response.status_code == 200, response.status_code


def test_identify_without_a_robot_answers_503(client):
    response = client.post("/api/robots/go2_1/identify")

    assert response.status_code == ROBOT_UNAVAILABLE_CODE, response.status_code
    assert response.get_json()["accepted"] is False


def test_identify_an_unknown_robot_answers_409(client):
    response = client.post("/api/robots/alpha-01/identify")

    assert response.status_code == MISSION_REFUSED_CODE, response.status_code
    assert "Robot inconnu" in response.get_json()["message"]


def test_identify_accepted(client, monkeypatch):
    identified = []

    def identify(robot_id):
        identified.append(robot_id)
        return True, "Identifying"

    monkeypatch.setattr(extensions.robot_client, "identify", identify)
    response = client.post("/api/robots/go2_1/identify")

    assert response.status_code == 200, response.status_code
    assert response.get_json() == {"id": "go2_1", "accepted": True, "message": "Identifying"}
    assert identified == ["go2_1"]


def test_identify_refused_answers_409_with_the_reason(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "identify",
                        lambda robot_id: (False, "A mission is running"))
    response = client.post("/api/robots/go2_1/identify")

    assert response.status_code == MISSION_REFUSED_CODE, response.status_code
    assert response.get_json()["message"] == "A mission is running"


def test_states_reported_before_the_answer_to_the_start_are_recorded(client, monkeypatch):
    def start(robot_id, algorithm_id):
        emit_state_update(robot_id, RobotState.STARTING)
        emit_state_update(robot_id, RobotState.EXPLORING)
        return True, "ok"

    monkeypatch.setattr(extensions.robot_client, "start_mission", start)
    client.post("/api/mission/start", json=ROBOTS)

    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["event"] for event in events] == ["STARTING", "EXPLORING"]


def test_a_state_from_before_the_click_is_not_recorded(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    emit_state_update("go2_1", RobotState.IDLE)
    client.post("/api/mission/start", json=ROBOTS)
    emit_state_update("go2_1", RobotState.EXPLORING)

    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["event"] for event in events] == ["EXPLORING"]


def test_a_refused_start_does_not_disturb_the_mission_already_running(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    client.post("/api/mission/start", json=ROBOTS)
    emit_state_update("go2_1", RobotState.EXPLORING)

    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (False, "running"))
    client.post("/api/mission/start", json=ROBOTS)
    emit_state_update("go2_1", RobotState.IDLE)

    assert client.get("/api/missions").get_json()["total"] == 1
    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["event"] for event in events] == ["EXPLORING", "IDLE"]


def test_no_mission_starts_while_another_one_is_running(client, monkeypatch):
    started = []
    monkeypatch.setattr(extensions.robot_client, "start_mission",
                        lambda robot_id, algorithm_id: started.append(robot_id) or (True, "ok"))
    client.post("/api/mission/start", json={"robots": ["go2_1", "go2_2"]})
    emit_state_update("go2_1", RobotState.EXPLORING)
    emit_state_update("go2_2", RobotState.EXPLORING)
    emit_state_update("go2_1", RobotState.IDLE)

    response = client.post("/api/mission/start", json={"robots": ["go2_1"]})
    emit_state_update("go2_2", RobotState.IDLE)

    assert response.status_code == MISSION_REFUSED_CODE
    assert "go2_2" in response.get_json()["results"]["go2_1"]["message"]
    assert sorted(started) == ["go2_1", "go2_2"]
    missions = client.get("/api/missions").get_json()["missions"]
    assert [(mission["id"], mission["status"]) for mission in missions] == [(1, "finished")]


def test_a_mission_can_start_once_the_last_one_is_over(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    client.post("/api/mission/start", json=ROBOTS)
    emit_state_update("go2_1", RobotState.EXPLORING)
    emit_state_update("go2_1", RobotState.IDLE)

    assert client.post("/api/mission/start", json=ROBOTS).status_code == 200
    assert client.get("/api/missions").get_json()["total"] == 2


def test_a_mission_over_before_the_answer_arrives_does_not_stay_open(client, monkeypatch):
    def start(robot_id, algorithm_id):
        emit_state_update(robot_id, RobotState.STARTING)
        emit_state_update(robot_id, RobotState.IDLE)
        return True, "ok"

    monkeypatch.setattr(extensions.robot_client, "start_mission", start)
    client.post("/api/mission/start", json=ROBOTS)
    emit_state_update("go2_1", RobotState.IDENTIFYING)

    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["event"] for event in events] == ["STARTING", "IDLE"]


def test_early_states_of_a_robot_that_refused_are_not_recorded(client, monkeypatch):
    def start(robot_id, algorithm_id):
        emit_state_update(robot_id, RobotState.STARTING)
        return robot_id == "go2_1", "ok"

    monkeypatch.setattr(extensions.robot_client, "start_mission", start)
    client.post("/api/mission/start", json={"robots": ["go2_1", "go2_2"]})

    events = client.get("/api/missions/1/logs").get_json()["events"]
    assert [event["robot"] for event in events] == ["go2_1"]


def test_a_mission_map_is_the_map_the_dashboard_last_got_before_the_mission_ended(client, monkeypatch):
    monkeypatch.setattr(socket_events, "latest_map", None)
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    client.post("/api/mission/start", json=ROBOTS)
    emit_map_update(GRID)
    emit_state_update("go2_1", RobotState.IDLE)

    response = client.get("/api/missions/1/map")
    assert response.status_code == 200, response.status_code
    assert response.get_json() == map_update(GRID)


def test_a_mission_keeps_the_distance_its_robot_reports_when_it_ends(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    monkeypatch.setitem(extensions.robot_client._status, "go2_1", {"state": RobotState.IDLE, "battery": None})

    client.post("/api/mission/start", json=ROBOTS)
    for message in ({"state": 1, "mission_distance": 1.5}, {"state": 0, "mission_distance": 4.26}):
        emit_state_update("go2_1", extensions.robot_client.record_state("go2_1", message))

    assert client.get("/api/missions").get_json()["missions"][0]["distance"] == 4.26
    assert client.get("/api/missions/1/logs").get_json()["distances"] == {"go2_1": 4.26}


def test_the_map_of_a_mission_without_one_answers_404(client, monkeypatch):
    monkeypatch.setattr(socket_events, "latest_map", None)
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    client.post("/api/mission/start", json=ROBOTS)
    emit_map_update(GRID)

    assert client.get("/api/missions/1/map").status_code == NOT_FOUND_CODE
    assert client.get("/api/missions/999/map").status_code == NOT_FOUND_CODE
    assert client.get("/api/missions/1/map/pgm").status_code == NOT_FOUND_CODE
    assert client.get("/api/missions/1/map/yaml").status_code == NOT_FOUND_CODE


def test_a_mission_map_can_be_exported_as_pgm_and_yaml(client, monkeypatch):
    monkeypatch.setattr(socket_events, "latest_map", None)
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))

    client.post("/api/mission/start", json=ROBOTS)
    emit_map_update(GRID)
    emit_state_update("go2_1", RobotState.IDLE)

    pgm_response = client.get("/api/missions/1/map/pgm")
    assert pgm_response.status_code == 200
    assert pgm_response.data.startswith(b"P5\n")
    assert "mission_1.pgm" in pgm_response.headers["Content-Disposition"]

    yaml_response = client.get("/api/missions/1/map/yaml")
    assert yaml_response.status_code == 200
    assert "image: mission_1.pgm\n" in yaml_response.get_data(as_text=True)
    assert "mission_1.yaml" in yaml_response.headers["Content-Disposition"]
def test_return_to_base_accepted(client, monkeypatch):
    returned = []

    def return_home(robot_id):
        returned.append(robot_id)
        return True, "Return-home started"

    monkeypatch.setattr(extensions.robot_client, "return_home", return_home)
    response = client.post("/api/missions/return-to-base", json=ROBOTS)

    assert response.status_code == 200, response.status_code
    assert response.get_json()["status"] == "returning"
    assert sorted(returned) == sorted(extensions.robot_client.robot_ids)


def test_return_to_base_without_a_robot_answers_503(client):
    response = client.post("/api/missions/return-to-base", json=ROBOTS)

    assert response.status_code == ROBOT_UNAVAILABLE_CODE, response.status_code


def test_get_battery_threshold_returns_default(client, monkeypatch):
    import api_routes
    monkeypatch.setattr(api_routes, "_battery_threshold", 30.0)
    response = client.get("/api/config/battery-threshold")

    assert response.status_code == 200, response.status_code
    assert response.get_json()["threshold"] == 30.0


def test_put_battery_threshold_updates_and_forwards_to_robots(client, monkeypatch):
    import api_routes
    monkeypatch.setattr(api_routes, "_battery_threshold", 30.0)
    updated = {}

    def set_threshold(robot_id, threshold):
        updated[robot_id] = threshold
        return True, "Battery threshold updated"

    monkeypatch.setattr(extensions.robot_client, "set_battery_threshold", set_threshold)
    response = client.put("/api/config/battery-threshold", json={"threshold": 45, "robots": ["go2_1"]})

    assert response.status_code == 200, response.status_code
    assert response.get_json()["threshold"] == 45.0
    assert updated == {"go2_1": 45.0}
    assert client.get("/api/config/battery-threshold").get_json()["threshold"] == 45.0


def test_put_battery_threshold_rejects_invalid_values(client):
    for payload in ({}, {"threshold": -5}, {"threshold": 101}, {"threshold": "high"}, {"threshold": True}):
        response = client.put("/api/config/battery-threshold", json=payload)
        assert response.status_code == BAD_REQUEST_CODE, payload


def test_put_battery_threshold_without_a_robot_answers_503(client):
    response = client.put("/api/config/battery-threshold", json={"threshold": 25})

    assert response.status_code == ROBOT_UNAVAILABLE_CODE, response.status_code


def test_missions_analysis_is_empty_before_the_first_completed_mission(client):
    extensions.mission_logger.start(["go2_1"])

    response = client.get("/api/missions/analysis")

    assert response.status_code == 200, response.status_code
    assert response.get_json() == {"missions": []}


def test_missions_analysis_returns_the_completed_missions_oldest_first(client):
    for _ in range(2):
        extensions.mission_logger.start(["go2_1"])
        extensions.mission_logger.track("go2_1", 100.0, (0.0, 0.0))
        emit_map_update(GRID)
        extensions.mission_logger.track("go2_1", 97.0, (0.0, 2.0))
        emit_state_update("go2_1", RobotState.IDLE)
    extensions.mission_logger.start(["go2_1"])

    missions = client.get("/api/missions/analysis").get_json()["missions"]

    assert [mission["id"] for mission in missions] == [1, 2]
    assert missions[0]["robots"] == ["go2_1"]
    assert missions[0]["exploredAreaM2"] == 0.01
    assert missions[0]["distanceM"] == 2.0
    assert missions[0]["batteryUsed"] == 3.0
    assert missions[0]["batteryCurve"] == [{"distance": 0.0, "battery": 100.0}, {"distance": 2.0, "battery": 97.0}]
