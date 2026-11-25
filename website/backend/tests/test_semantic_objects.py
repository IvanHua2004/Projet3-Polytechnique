import extensions
from constants.socket_event import SocketEvent
from main import app
from robot_client import RobotClient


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
