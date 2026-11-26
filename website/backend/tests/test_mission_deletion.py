import pytest

import extensions
from constants.http_status import BAD_REQUEST_CODE, MISSION_REFUSED_CODE, NOT_FOUND_CODE, OK_CODE
from constants.mission import MissionDeletion, MissionKind
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from main import app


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


def test_a_blocked_trajectory_does_not_land_on_an_older_mission_once_the_latest_is_deleted(missions):
    missions.start(["go2_1"], kind=MissionKind.TRAJECTORY)
    missions.log("go2_1", RobotState.IDLE)
    missions.start(["go2_1"], kind=MissionKind.TRAJECTORY)
    missions.log("go2_1", RobotState.IDLE)
    latest = max(mission["id"] for mission in missions.missions())
    assert missions.delete(latest) == MissionDeletion.DELETED

    assert missions.log_blocked_trajectory("go2_1") is False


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


def test_mission_ids_that_are_not_numbers_are_refused(client, missions):
    assert client.delete("/api/missions?ids=1,x").status_code == BAD_REQUEST_CODE
    assert missions.mission(1) is not None
