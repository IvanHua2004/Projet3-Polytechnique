import pytest

import extensions
from constants.http_status import BAD_REQUEST_CODE, MISSION_REFUSED_CODE, NOT_FOUND_CODE, OK_CODE
from constants.mission import MissionDeletion
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from main import app
from schemas import parse_mission_ids


@pytest.fixture
def missions():
    """Mission 1 over, mission 2 running."""
    logger = extensions.mission_logger
    logger.start(["go2_1"])
    logger.log("go2_1", RobotState.IDLE)
    logger.start(["go2_2"])
    return logger


def test_a_mission_that_is_over_is_deleted(client, missions):
    response = client.delete("/api/missions/1")

    assert response.status_code == OK_CODE
    assert response.get_json()["message"] == "Mission 1 supprimée"
    assert [mission["id"] for mission in client.get("/api/missions").get_json()["missions"]] == [2]
    assert client.get("/api/missions/1/logs").status_code == NOT_FOUND_CODE


def test_a_running_mission_is_kept(client, missions):
    response = client.delete("/api/missions/2")

    assert response.status_code == MISSION_REFUSED_CODE
    assert "en cours" in response.get_json()["message"]
    assert missions.mission(2) is not None


def test_an_unknown_mission_answers_404(client, missions):
    assert client.delete("/api/missions/9").status_code == NOT_FOUND_CODE


def test_every_mission_that_is_over_is_deleted_at_once(client, missions):
    response = client.delete("/api/missions")

    assert response.status_code == OK_CODE
    assert response.get_json()["deleted"] == 1
    assert [mission["id"] for mission in client.get("/api/missions").get_json()["missions"]] == [2]


def test_the_dashboards_hear_of_a_deletion(client, missions):
    dashboard = extensions.socketio.test_client(app)
    dashboard.get_received()

    client.delete("/api/missions/1")

    assert any(message["name"] == SocketEvent.MISSIONS_UPDATE for message in dashboard.get_received())


def test_a_mission_deleted_twice_is_missing_the_second_time(missions):
    assert missions.delete(1) == MissionDeletion.DELETED
    assert missions.delete(1) == MissionDeletion.MISSING


def test_a_trajectory_recorded_before_cannot_be_deleted_as_a_mission(missions):
    trajectory = missions._missions.insert({"started_at": "2026-11-24T10:00:00+00:00", "kind": "TRAJECTORY",
                                            "robots": ["go2_1"], "events": []})

    assert missions.delete(trajectory) == MissionDeletion.MISSING
    assert missions.delete_finished([trajectory]) == 0


def test_nothing_to_delete_deletes_nothing(client):
    extensions.mission_logger.start(["go2_1"])

    assert client.delete("/api/missions").get_json()["deleted"] == 0


def test_only_the_missions_chosen_are_deleted(client, missions):
    missions.start(["go2_1"])
    missions.log("go2_1", RobotState.IDLE)

    response = client.delete("/api/missions?ids=1,2,9")

    assert response.status_code == OK_CODE
    assert response.get_json()["deleted"] == 1
    assert sorted(mission["id"] for mission in client.get("/api/missions").get_json()["missions"]) == [2, 3]


@pytest.mark.parametrize("ids", ["1,x", "", "1,,2", "-1", " 1", "1_0"])
def test_mission_ids_that_are_not_a_list_of_numbers_are_refused(client, missions, ids):
    assert client.delete(f"/api/missions?ids={ids}").status_code == BAD_REQUEST_CODE
    assert missions.mission(1) is not None


def test_mission_ids_are_read_in_order_and_no_list_means_none():
    assert parse_mission_ids("3,1,3") == [3, 1, 3]
    assert parse_mission_ids(None) is None
    with pytest.raises(ValueError, match="« 1,x »"):
        parse_mission_ids("1,x")


def test_a_running_mission_chosen_is_kept(client, missions):
    response = client.delete("/api/missions?ids=2,2")

    assert response.get_json()["deleted"] == 0
    assert missions.mission(2) is not None
