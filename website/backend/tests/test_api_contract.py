"""The routes the rest of the system depends on, as docs/api-contract.md defines them.

This is a smoke test, not a test of the API's behaviour: almost every route
still answers 418, so what is checked here is that they are registered and that
the two the robot bridge actually uses turn the robot's answer, or its
absence, into the right status code.
"""

import extensions
from constants.http_status import (
    MISSION_REFUSED_CODE,
    NOT_IMPLEMENTED_CODE,
    ROBOT_UNAVAILABLE_CODE,
)
from constants.mission import DEFAULT_ALGORITHM_ID

ROBOTS = {"robots": ["go2"]}


def test_unimplemented_route_is_registered(client):
    # Registered, and answering the agreed placeholder rather than 404. A 404
    # here means the blueprint stopped being registered at all.
    assert client.get("/api/robots").status_code == NOT_IMPLEMENTED_CODE


# No robot is reachable from a test, which is the real situation in CI too:
# robot_client was never connected, so every command fails the same way the
# dashboard would see with the robot switched off.
def test_mission_start_without_a_robot_answers_503(client):
    response = client.post("/api/mission/start", json=ROBOTS)

    assert response.status_code == ROBOT_UNAVAILABLE_CODE, response.status_code
    assert response.get_json()["message"]


def test_mission_stop_without_a_robot_answers_503(client):
    response = client.post("/api/mission/stop", json=ROBOTS)

    assert response.status_code == ROBOT_UNAVAILABLE_CODE, response.status_code


# The robot's answers, faked at robot_client, the one place that speaks ROS.
def test_mission_start_accepted_returns_the_algorithm_id(client, monkeypatch):
    sent = {}

    def accept(robot_id, algorithm_id):
        sent["algorithm_id"] = algorithm_id
        return True, "accepted"

    monkeypatch.setattr(extensions.robot_client, "start_mission", accept)
    response = client.post("/api/mission/start", json=ROBOTS)

    assert response.status_code == 200, response.status_code
    assert response.get_json()["algorithmId"] == DEFAULT_ALGORITHM_ID
    assert sent["algorithm_id"] == DEFAULT_ALGORITHM_ID


def test_mission_start_refused_answers_409_with_the_reason(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission",
                        lambda robot_id, algorithm_id: (False, "A mission is already running"))
    response = client.post("/api/mission/start", json=ROBOTS)

    assert response.status_code == MISSION_REFUSED_CODE, response.status_code
    assert response.get_json()["message"] == "A mission is already running"


def test_mission_stop_accepted(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "stop_mission",
                        lambda robot_id: (True, "Mission stopped"))
    response = client.post("/api/mission/stop", json=ROBOTS)

    assert response.status_code == 200, response.status_code
