import extensions
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from main import app
from robot_client import RobotClient
from socket_events import emit_semantic_objects_update, emit_state_update

HAZARD_MESSAGE = {"objects": [
    {"id": "go2_1:hazard:1", "category": "hazard", "x": 1.0, "y": 2.0, "confidence": 0.7, "detected_by": "go2_1"}]}


def report(robot_id, number, category, x, y, confidence=0.7):
    return {"id": f"{robot_id}:{category}:{number}", "category": category, "x": x, "y": y,
            "confidence": confidence, "detected_by": robot_id}


def two_robots():
    return RobotClient("localhost", 9090, ["go2_1", "go2_2"])


def test_one_robots_report_is_listed_under_its_id():
    assert two_robots().record_semantic_objects("go2_1", HAZARD_MESSAGE) == [
        {"id": "go2_1:hazard:1", "category": "hazard", "x": 1.0, "y": 2.0, "confidence": 0.7, "detectedBy": "go2_1"}]


def test_two_robots_seeing_one_object_give_one_marker_that_keeps_its_id():
    client = two_robots()
    client.record_semantic_objects("go2_1", HAZARD_MESSAGE)

    merged = client.record_semantic_objects("go2_2", {"objects": [report("go2_2", 4, "hazard", 1.4, 2.0, 0.9)]})

    assert merged == [
        {"id": "go2_1:hazard:1", "category": "hazard", "x": 1.2, "y": 2.0, "confidence": 0.9,
         "detectedBy": "go2_1, go2_2"}]


def test_an_unchanged_report_changes_nothing():
    client = two_robots()
    client.record_semantic_objects("go2_1", HAZARD_MESSAGE)

    assert client.record_semantic_objects("go2_1", HAZARD_MESSAGE) is None


def test_two_objects_one_robot_reports_close_together_stay_two():
    client = two_robots()

    objects = client.record_semantic_objects(
        "go2_1", {"objects": [report("go2_1", 1, "crate", 0.0, 0.0), report("go2_1", 2, "crate", 0.6, 0.0)]})

    assert [obj["id"] for obj in objects] == ["go2_1:crate:1", "go2_1:crate:2"]


def test_objects_of_other_categories_never_merge():
    client = two_robots()
    client.record_semantic_objects("go2_1", HAZARD_MESSAGE)

    objects = client.record_semantic_objects("go2_2", {"objects": [report("go2_2", 1, "pillar", 1.1, 2.0)]})

    assert sorted(obj["category"] for obj in objects) == ["hazard", "pillar"]


def test_an_unknown_category_or_a_place_that_is_not_a_number_is_dropped():
    client = two_robots()

    objects = client.record_semantic_objects("go2_1", {"objects": [
        report("go2_1", 1, "medkit", 0.0, 0.0),
        report("go2_1", 2, "crate", float("nan"), 0.0),
        report("go2_1", 3, "crate", "left", 0.0),
        report("go2_1", 4, "crate", 1.0, 1.0)]})

    assert [obj["id"] for obj in objects] == ["go2_1:crate:4"]


def test_a_robot_that_goes_silent_keeps_its_objects():
    client = two_robots()
    client.record_semantic_objects("go2_1", HAZARD_MESSAGE)

    client.record_semantic_objects("go2_2", {"objects": []})

    assert [obj["id"] for obj in client.semantic_objects()] == ["go2_1:hazard:1"]


def test_get_semantic_objects_and_socket_connect(monkeypatch):
    sample = [{"id": "go2_1:crate:1", "category": "crate", "x": -4.5, "y": -3.0, "confidence": 0.85,
               "detectedBy": "go2_1"}]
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
