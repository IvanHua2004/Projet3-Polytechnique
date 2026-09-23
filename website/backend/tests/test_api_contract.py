"""The routes the rest of the system depends on, as docs/api-contract.md defines them.

This is a smoke test, not a test of the API's behaviour: almost every route
still answers 418, so what is checked here is that they are registered and that
the two the robot bridge actually uses answer with the payload it expects.
"""

from constants.http_status import NOT_IMPLEMENTED_CODE
from constants.mission import DEFAULT_ALGORITHM_ID

ROBOTS = {"robots": ["go2"]}


def test_unimplemented_route_is_registered(client):
    # Registered, and answering the agreed placeholder rather than 404. A 404
    # here means the blueprint stopped being registered at all.
    assert client.get("/api/robots").status_code == NOT_IMPLEMENTED_CODE


def test_mission_start_returns_the_algorithm_id(client):
    # The start response has to carry the algorithm id, because that is what
    # the robot's node_controller looks up to decide which algorithm to launch.
    response = client.post("/api/mission/start", json=ROBOTS)

    assert response.status_code == 200, response.status_code
    assert response.get_json()["algorithmId"] == DEFAULT_ALGORITHM_ID


def test_mission_stop_is_accepted(client):
    response = client.post("/api/mission/stop", json=ROBOTS)

    assert response.status_code == 200, response.status_code
