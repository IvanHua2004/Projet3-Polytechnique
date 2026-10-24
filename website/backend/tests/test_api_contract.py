import threading

import extensions
from constants.http_status import (
    MISSION_REFUSED_CODE,
    NOT_IMPLEMENTED_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import DEFAULT_ALGORITHM_ID

ROBOTS = {"robots": ["go2_1"]}


def test_unimplemented_route_is_registered(client):
    assert client.get("/api/missions").status_code == NOT_IMPLEMENTED_CODE


def test_list_robots_returns_every_configured_robot_offline_until_it_reports(client):
    response = client.get("/api/robots")

    assert response.status_code == 200, response.status_code
    assert response.get_json() == {
        "robots": [{"id": robot_id, "state": "OFFLINE", "battery": None}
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
    assert "Unknown robot" in response.get_json()["results"]["alpha-01"]["message"]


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
    assert "Unknown robot" in response.get_json()["message"]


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


def test_return_to_base_accepted(client, monkeypatch):
    returned = []

    def return_home(robot_id):
        returned.append(robot_id)
        return True, "Return-home started"

    monkeypatch.setattr(extensions.robot_client, "return_home", return_home)
    response = client.post("/api/missions/return-to-base", json=ROBOTS)

    assert response.status_code == 200, response.status_code
    assert response.get_json()["status"] == "returning"
    assert returned == ["go2_1"]


def test_return_to_base_without_a_robot_answers_503(client):
    response = client.post("/api/missions/return-to-base", json=ROBOTS)

    assert response.status_code == ROBOT_UNAVAILABLE_CODE, response.status_code


def test_robot_return_home_accepted(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "return_home",
                        lambda robot_id: (True, "Return-home started"))
    response = client.post("/api/robots/go2_1/return_home")

    assert response.status_code == 200, response.status_code
    assert response.get_json() == {"id": "go2_1", "accepted": True, "message": "Return-home started"}
