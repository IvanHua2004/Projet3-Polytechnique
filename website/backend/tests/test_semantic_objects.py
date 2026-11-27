import extensions
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from main import app
from robot_client import RobotClient
from socket_events import emit_semantic_objects_update, emit_state_update

HAZARD_MESSAGE = {"objects": [{"category": "hazard", "x": 1.0, "y": 2.0, "confidence": 0.7, "detected_by": "go2_1"}]}


def test_record_semantic_objects_merges_nearby_same_category():
    client = RobotClient("localhost", 9090, ["go2_1", "go2_2"])

    first = client.record_semantic_objects(
        "go2_1",
        {"objects": [{"category": "hazard", "x": 1.0, "y": 2.0, "confidence": 0.7, "detected_by": "go2_1"}]},
    )
    assert first == [
        {"id": "hazard-1", "category": "hazard", "x": 1.0, "y": 2.0, "confidence": 0.7, "detectedBy": "go2_1"}
    ]

    # Duplicate observation from go2_2 within 1.0m merges into the same marker.
    merged = client.record_semantic_objects(
        "go2_2",
        {"objects": [{"category": "hazard", "x": 1.4, "y": 2.0, "confidence": 0.9, "detected_by": "go2_2"}]},
    )
    assert merged == [
        {"id": "hazard-1", "category": "hazard", "x": 1.2, "y": 2.0, "confidence": 0.9, "detectedBy": "go2_1, go2_2"}
    ]

    # Unchanged message returns None.
    assert client.record_semantic_objects(
        "go2_2",
        {"objects": [{"category": "hazard", "x": 1.4, "y": 2.0, "confidence": 0.9, "detected_by": "go2_2"}]},
    ) is None


def test_get_semantic_objects_and_socket_connect(monkeypatch):
    sample = [{"id": "crate-1", "category": "crate", "x": -4.5, "y": -3.0, "confidence": 0.85, "detectedBy": "go2_1"}]
    monkeypatch.setattr(extensions.robot_client, "semantic_objects", lambda: sample)
    monkeypatch.setattr(extensions.robot_client, "robots", lambda: [])

    response = app.test_client().get("/api/semantic-objects")
    assert response.status_code == 200
    assert response.get_json() == {"objects": sample}

    received = extensions.socketio.test_client(app).get_received()
    assert {"name": SocketEvent.SEMANTIC_OBJECTS_UPDATE, "args": [sample], "namespace": "/"} in received


def test_clear_semantic_objects_forgets_every_robot():
    client = RobotClient("localhost", 9090, ["go2_1"])
    client.record_semantic_objects("go2_1", HAZARD_MESSAGE)

    client.clear_semantic_objects()

    assert client.semantic_objects() == []
    assert client.record_semantic_objects("go2_1", HAZARD_MESSAGE) is not None


def test_starting_a_mission_clears_the_semantic_map(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    extensions.robot_client.record_semantic_objects("go2_1", HAZARD_MESSAGE)
    socket = extensions.socketio.test_client(app)
    socket.get_received()

    client.post("/api/mission/start", json={"robots": ["go2_1"]})

    assert extensions.robot_client.semantic_objects() == []
    assert {"name": SocketEvent.SEMANTIC_OBJECTS_UPDATE, "args": [[]], "namespace": "/"} in socket.get_received()


def test_a_mission_keeps_the_semantic_objects_found_during_it(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda robot_id, algorithm_id: (True, "ok"))
    client.post("/api/mission/start", json={"robots": ["go2_1"]})
    found = extensions.robot_client.record_semantic_objects("go2_1", HAZARD_MESSAGE)
    emit_semantic_objects_update(found)
    emit_state_update("go2_1", RobotState.EXPLORING)
    emit_state_update("go2_1", RobotState.IDLE)

    mission = client.get("/api/missions/1/logs").get_json()

    assert [obj["category"] for obj in mission["semanticObjects"]] == ["hazard"]
