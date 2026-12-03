import pytest

import api_routes
import extensions
import simulation
import socket_events
from constants.http_status import BAD_REQUEST_CODE, MISSION_REFUSED_CODE, OK_CODE, ROBOT_UNAVAILABLE_CODE
from constants.mission import DEFAULT_BATTERY_THRESHOLD
from constants.mission_record_status import MissionRecordStatus
from constants.simulation import SimulationWorld
from constants.socket_event import SocketEvent
from robot_client import RobotUnavailable

ZONE = {"min": {"x": 0.0, "y": 0.0}, "max": {"x": 3.0, "y": 3.0}}
MAP = {"image": "old"}


@pytest.fixture(autouse=True)
def emitted(monkeypatch):
    events = []
    monkeypatch.setattr(extensions.socketio, "emit", lambda event, *data: events.append((event, *data)))
    monkeypatch.setattr(simulation, "_pending", False)
    monkeypatch.setattr(api_routes, "_battery_threshold", DEFAULT_BATTERY_THRESHOLD)
    yield events
    extensions.obstacles.clear()
    extensions.path_planner.update_map(None)


@pytest.fixture
def old_world(monkeypatch):
    extensions.obstacles["obstacle_1"] = {"name": "obstacle_1", "x": 1.0, "y": 1.0}
    extensions.geofence.store(ZONE)
    extensions.path_planner.update_map({"info": {}})
    monkeypatch.setattr(socket_events, "latest_map", MAP)
    monkeypatch.setattr(extensions.robot_client, "_semantic_objects", [{"id": "a"}])
    monkeypatch.setattr(extensions.robot_client, "_trajectories", {"go2_1": {"status": "RUNNING"}})


def answer(monkeypatch, accepted, message="ok"):
    worlds = []

    def reset_simulation(world):
        worlds.append(world)
        return accepted, message

    monkeypatch.setattr(extensions.robot_client, "reset_simulation", reset_simulation)
    return worlds


def test_a_reset_without_a_world_relaunches_on_a_new_random_one(client, monkeypatch):
    worlds = answer(monkeypatch, True)

    client.post("/api/simulation/reset")

    assert worlds == [SimulationWorld.RANDOM]


def test_a_reset_can_relaunch_on_the_tunnels_world(client, monkeypatch):
    worlds = answer(monkeypatch, True)

    response = client.post("/api/simulation/reset", json={"world": "tunnels"})

    assert response.status_code == OK_CODE
    assert worlds == [SimulationWorld.TUNNELS]


def test_an_unknown_world_answers_400_and_asks_nothing(client, monkeypatch, old_world):
    worlds = answer(monkeypatch, True)

    response = client.post("/api/simulation/reset", json={"world": "moon"})
    simulation.on_disconnect()

    assert response.status_code == BAD_REQUEST_CODE
    assert response.get_json()["accepted"] is False
    assert worlds == []
    assert extensions.geofence.zone == ZONE


def test_an_accepted_reset_answers_200_and_interrupts_the_running_mission(client, monkeypatch, emitted):
    answer(monkeypatch, True)
    mission_id = extensions.mission_logger.start(["go2_1"])

    response = client.post("/api/simulation/reset")

    assert response.status_code == OK_CODE
    assert extensions.mission_logger.running_robots() == set()
    mission = next(m for m in extensions.mission_logger.missions() if m["id"] == mission_id)
    assert mission["status"] == MissionRecordStatus.INTERRUPTED
    assert (SocketEvent.MISSIONS_UPDATE,) in emitted


def test_an_interrupted_mission_keeps_its_map(client, monkeypatch):
    answer(monkeypatch, True)
    mission_id = extensions.mission_logger.start(["go2_1"])
    extensions.mission_logger.update_map(MAP)

    client.post("/api/simulation/reset")
    simulation.on_disconnect()

    document = next(d for d in extensions.mission_logger.documents() if d["id"] == mission_id)
    assert document["map"] == MAP


def test_the_battery_threshold_is_back_to_the_one_the_new_robots_start_with(client, monkeypatch):
    answer(monkeypatch, True)
    monkeypatch.setattr(api_routes, "_battery_threshold", 55.0)

    client.post("/api/simulation/reset")

    assert client.get("/api/config/battery-threshold").get_json()["threshold"] == DEFAULT_BATTERY_THRESHOLD


def test_the_old_world_stays_until_the_old_simulation_is_gone(client, monkeypatch, old_world):
    answer(monkeypatch, True)

    client.post("/api/simulation/reset")

    assert extensions.geofence.zone == ZONE
    assert socket_events.latest_map == MAP


def test_the_old_world_is_forgotten_when_the_connection_drops(client, monkeypatch, old_world, emitted):
    answer(monkeypatch, True)
    client.post("/api/simulation/reset")

    simulation.on_disconnect()

    assert extensions.obstacles == {}
    assert extensions.geofence.zone is None
    assert extensions.path_planner._grid is None
    assert extensions.robot_client.semantic_objects() == []
    assert extensions.robot_client.trajectories() == []
    assert socket_events.latest_map is None
    assert (SocketEvent.OBSTACLES_UPDATE, []) in emitted
    assert (SocketEvent.SEMANTIC_OBJECTS_UPDATE, []) in emitted
    assert (SocketEvent.GEOFENCE_UPDATE, {"zone": None}) in emitted
    assert (SocketEvent.SIMULATION_RESET,) in emitted


def test_a_lost_connection_without_a_reset_forgets_nothing(old_world, emitted):
    simulation.on_disconnect()

    assert extensions.geofence.zone == ZONE
    assert socket_events.latest_map == MAP
    assert emitted == []


def test_only_the_first_lost_connection_after_a_reset_forgets_the_world(client, monkeypatch):
    answer(monkeypatch, True)
    client.post("/api/simulation/reset")
    simulation.on_disconnect()
    extensions.geofence.store(ZONE)

    simulation.on_disconnect()

    assert extensions.geofence.zone == ZONE


def test_a_refused_reset_answers_409_with_the_reason_and_changes_nothing(client, monkeypatch, old_world):
    answer(monkeypatch, False, "conteneur de développement")
    extensions.mission_logger.start(["go2_1"])

    response = client.post("/api/simulation/reset")
    simulation.on_disconnect()

    assert response.status_code == MISSION_REFUSED_CODE
    assert "développement" in response.get_json()["message"]
    assert extensions.mission_logger.running_robots() == {"go2_1"}
    assert extensions.geofence.zone == ZONE


def test_an_unreachable_simulation_answers_503_and_changes_nothing(client, monkeypatch, old_world):
    def unreachable(_world):
        raise RobotUnavailable("injoignable")

    monkeypatch.setattr(extensions.robot_client, "reset_simulation", unreachable)

    response = client.post("/api/simulation/reset")
    simulation.on_disconnect()

    assert response.status_code == ROBOT_UNAVAILABLE_CODE
    assert extensions.geofence.zone == ZONE


def test_a_second_click_refused_meanwhile_does_not_cancel_the_first_reset(client, monkeypatch, old_world):
    answer(monkeypatch, True)
    client.post("/api/simulation/reset")
    answer(monkeypatch, False, "déjà en cours")
    client.post("/api/simulation/reset")

    simulation.on_disconnect()

    assert extensions.geofence.zone is None
    assert extensions.obstacles == {}
