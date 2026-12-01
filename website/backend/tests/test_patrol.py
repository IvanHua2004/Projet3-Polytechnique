"""Patrols (R.F.29): started and stopped from the dashboard, each robot photographing its checkpoints."""

import base64
import io
import json

import pytest
from PIL import Image

import api_routes
import extensions
import socket_events
from constants.http_status import (
    BAD_REQUEST_CODE,
    MISSION_REFUSED_CODE,
    NOT_FOUND_CODE,
    OK_CODE,
    SERVER_ERROR_CODE,
)
from constants.mission import MissionKind
from constants.mission_record_status import MissionRecordStatus
from constants.patrol import MAX_CHECKPOINTS
from constants.robot_state import RobotState
from constants.socket_event import SocketEvent
from constants.trajectory import TRAJECTORY_BLOCKED_EVENT, TrajectoryStatus
from main import app
from map_image import map_update
from patrol_snapshots import SnapshotStore, to_jpeg
from robot_client import RobotClient
from socket_events import emit_patrol_snapshot, emit_state_update, emit_trajectory_update

CHECKPOINTS = {
    "go2_1": [{"x": 1.0, "y": 2.0}, {"x": 3.0, "y": 2.0}],
    "go2_2": [{"x": -1.0, "y": 0.5}, {"x": -1.0, "y": -2.5}, {"x": 0.0, "y": -2.5}],
}
RED, GREEN, BLUE = (255, 0, 0), (0, 255, 0), (0, 0, 255)
# A 10 m square map centred on the origin, 0.5 m a cell: every checkpoint above is on it.
MAP_SIZE_CELLS = 20
MAP_RESOLUTION_M = 0.5
MAP_ORIGIN_M = -5.0
FREE, OCCUPIED, UNKNOWN = 0, 100, -1


def grid(cells):
    """A nav_msgs/OccupancyGrid as rosbridge sends it."""
    return {"info": {"width": MAP_SIZE_CELLS, "height": MAP_SIZE_CELLS, "resolution": MAP_RESOLUTION_M,
                     "origin": {"position": {"x": MAP_ORIGIN_M, "y": MAP_ORIGIN_M}}},
            "data": cells}


def cell_of(x, y):
    """The index in an OccupancyGrid's data, row by row from the map's lower edge, of the cell under (x, y)."""
    return (int((y - MAP_ORIGIN_M) / MAP_RESOLUTION_M) * MAP_SIZE_CELLS
            + int((x - MAP_ORIGIN_M) / MAP_RESOLUTION_M))


def set_map(monkeypatch, cells):
    monkeypatch.setattr(socket_events, "latest_map", map_update(grid(cells)))


def raw_image(encoding="rgb8", pixels=(RED, GREEN)):
    """A sensor_msgs/Image one pixel high, as rosbridge sends it: data in base64."""
    data = bytes(channel for pixel in pixels for channel in pixel)
    return {"encoding": encoding, "width": len(pixels), "height": 1, "step": len(data),
            "data": base64.b64encode(data).decode("ascii")}


def snapshot_message(checkpoint=0, lap=1, image=None):
    return {"robot_id": "go2_1", "checkpoint": checkpoint, "checkpoint_count": 2, "lap": lap,
            "position": {"x": 1.0, "y": 2.0, "z": 0.0}, "has_image": image is not None,
            "image": image or {}}


def decoded(jpeg):
    return Image.open(io.BytesIO(jpeg))


@pytest.fixture
def accepting_robots(monkeypatch):
    """Robots that accept any patrol, and say NAVIGATING before answering, as the real ones do."""
    calls = []

    def start_patrol(robot_id, checkpoints):
        calls.append((robot_id, checkpoints))
        emit_state_update(robot_id, RobotState.NAVIGATING)
        return True, f"Patrouille de {len(checkpoints)} point(s) de contrôle"

    monkeypatch.setattr(extensions.robot_client, "start_patrol", start_patrol)
    return calls


@pytest.fixture(autouse=True)
def explored_map(no_map, monkeypatch):
    """The robots have explored the whole map, unless a test says otherwise."""
    set_map(monkeypatch, [FREE] * MAP_SIZE_CELLS ** 2)


@pytest.fixture
def emitted(monkeypatch):
    events = []
    monkeypatch.setattr(extensions.socketio, "emit", lambda event, *args, **_: events.append((event, *args)))
    return events


@pytest.fixture
def patrol(client, accepting_robots):
    """A running patrol of go2_1 and go2_2, mission 1."""
    assert client.post("/api/patrol/start", json={"robots": CHECKPOINTS}).status_code == OK_CODE


# --- Converting the camera's frames ---


def test_an_rgb_frame_becomes_a_jpeg_of_the_same_size():
    # One colour: JPEG blends the colours of neighbouring pixels.
    picture = decoded(to_jpeg(raw_image(pixels=(RED, RED))))

    assert picture.format == "JPEG"
    assert picture.size == (2, 1)
    red, _, _ = picture.getpixel((0, 0))
    assert red > 200


def test_a_bgr_frame_has_its_channels_put_back_in_order():
    red, _, blue = decoded(to_jpeg(raw_image("bgr8", (BLUE, BLUE)))).getpixel((0, 0))

    assert red > 200 and blue < 50


@pytest.mark.parametrize("image", [
    raw_image("32FC1"),
    {**raw_image(), "data": base64.b64encode(b"\x00\x01").decode("ascii")},
    {**raw_image(), "data": "not base64!"},
    {"encoding": "rgb8"},
])
def test_an_unreadable_frame_gives_no_jpeg(image):
    assert to_jpeg(image) is None


def test_the_store_finds_only_the_pictures_it_saved(tmp_path):
    store = SnapshotStore(str(tmp_path))

    store.save(3, 1, b"jpeg")

    with open(store.path(3, 1), "rb") as file:
        assert file.read() == b"jpeg"
    assert store.path(3, 2) is None


# --- Starting and stopping ---


def test_a_patrol_sends_each_robot_its_own_checkpoints(client, accepting_robots):
    response = client.post("/api/patrol/start", json={"robots": CHECKPOINTS})

    assert response.status_code == OK_CODE
    assert response.get_json()["missionId"] == 1
    assert sorted(accepting_robots) == sorted(CHECKPOINTS.items())


def test_a_patrol_is_one_mission_for_all_its_robots(client, patrol):
    missions = client.get("/api/missions").get_json()["missions"]

    assert [(mission["kind"], mission["robots"]) for mission in missions] == [
        (MissionKind.PATROL, ["go2_1", "go2_2"])]
    assert client.get("/api/patrol").get_json()["patrol"]["checkpoints"] == CHECKPOINTS


@pytest.mark.parametrize("body", [
    {},
    {"robots": {}},
    {"robots": {"go2_1": [{"x": 1.0, "y": 2.0}]}},
    {"robots": {"go2_1": [{"x": 1.0, "y": 2.0}, {"x": "a", "y": 1.0}]}},
    {"robots": {"go2_1": [{"x": 0.0, "y": 0.0}] * (MAX_CHECKPOINTS + 1)}},
    {"robots": [["go2_1", CHECKPOINTS["go2_1"]]]},
])
def test_a_bad_patrol_is_refused_before_reaching_the_robots(client, accepting_robots, body):
    assert client.post("/api/patrol/start", json=body).status_code == BAD_REQUEST_CODE
    assert accepting_robots == []


def unexplored_at(*points):
    cells = [FREE] * MAP_SIZE_CELLS ** 2
    for x, y in points:
        cells[cell_of(x, y)] = UNKNOWN
    return cells


def test_a_checkpoint_in_an_unexplored_part_of_the_map_is_refused(client, accepting_robots, monkeypatch):
    set_map(monkeypatch, unexplored_at((-1.0, -2.5), (0.0, -2.5)))

    response = client.post("/api/patrol/start", json={"robots": CHECKPOINTS})

    assert response.status_code == BAD_REQUEST_CODE
    assert response.get_json()["message"] == "go2_2 : point(s) de contrôle 2, 3 dans une zone non explorée de la carte"
    assert accepting_robots == []
    assert client.get("/api/missions").get_json()["total"] == 0


def test_a_checkpoint_off_the_map_is_refused(client, accepting_robots):
    off_the_map = {"go2_1": [{"x": 1.0, "y": 2.0}, {"x": 6.0, "y": 2.0}]}

    response = client.post("/api/patrol/start", json={"robots": off_the_map})

    assert response.status_code == BAD_REQUEST_CODE
    assert "point(s) de contrôle 2 " in response.get_json()["message"]
    assert accepting_robots == []


def test_a_checkpoint_on_a_detected_obstacle_is_explored(client, accepting_robots, monkeypatch):
    cells = [FREE] * MAP_SIZE_CELLS ** 2
    cells[cell_of(1.0, 2.0)] = OCCUPIED
    set_map(monkeypatch, cells)

    assert client.post("/api/patrol/start", json={"robots": CHECKPOINTS}).status_code == OK_CODE


def test_a_patrol_before_any_map_is_refused(client, accepting_robots, monkeypatch):
    monkeypatch.setattr(socket_events, "latest_map", None)

    response = client.post("/api/patrol/start", json={"robots": CHECKPOINTS})

    assert response.status_code == BAD_REQUEST_CODE
    assert response.get_json()["message"].startswith("Pas encore de carte")
    assert accepting_robots == []


def test_a_patrol_goes_on_with_the_robots_that_accepted(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_patrol",
                        lambda robot_id, _: (robot_id == "go2_1", "ok" if robot_id == "go2_1" else "busy"))

    response = client.post("/api/patrol/start", json={"robots": CHECKPOINTS})

    assert response.status_code == OK_CODE
    assert response.get_json()["results"]["go2_2"] == {"accepted": False, "message": "busy"}
    assert client.get("/api/patrol").get_json()["patrol"]["robots"] == ["go2_1"]


def test_a_patrol_no_robot_accepted_is_not_a_mission(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_patrol", lambda *_: (False, "The robot is busy"))

    assert client.post("/api/patrol/start", json={"robots": CHECKPOINTS}).status_code == MISSION_REFUSED_CODE
    assert client.get("/api/missions").get_json()["total"] == 0


def test_stopping_stops_the_robots_of_the_patrol(client, patrol, monkeypatch):
    stopped = []
    monkeypatch.setattr(extensions.robot_client, "stop_mission",
                        lambda robot_id: stopped.append(robot_id) or (True, "Stop forwarded"))

    assert client.post("/api/patrol/stop").status_code == OK_CODE
    assert sorted(stopped) == ["go2_1", "go2_2"]


def test_stopping_without_a_patrol_is_refused(client):
    assert client.post("/api/patrol/stop").status_code == MISSION_REFUSED_CODE


def test_a_stopped_patrol_is_finished(client, patrol):
    emit_state_update("go2_1", RobotState.IDLE)
    emit_state_update("go2_2", RobotState.IDLE)

    assert client.get("/api/missions/1/logs").get_json()["status"] == MissionRecordStatus.FINISHED
    assert client.get("/api/patrol").get_json()["patrol"]["running"] is False


def test_a_blocked_patrol_fails(client, patrol):
    emit_trajectory_update({"id": "go2_1", "status": TrajectoryStatus.BLOCKED, "waypointIndex": 0,
                            "waypointCount": 2, "waypoints": [], "message": "", "patrol": True, "lap": 3})
    emit_state_update("go2_1", RobotState.IDLE)
    emit_state_update("go2_2", RobotState.IDLE)

    mission = client.get("/api/missions/1/logs").get_json()
    assert mission["status"] == MissionRecordStatus.FAILED
    assert TRAJECTORY_BLOCKED_EVENT in [event["event"] for event in mission["events"]]


def test_a_blocked_manual_trajectory_does_not_fail_the_last_patrol(client, patrol):
    emit_state_update("go2_1", RobotState.IDLE)
    emit_state_update("go2_2", RobotState.IDLE)

    emit_trajectory_update({"id": "go2_1", "status": TrajectoryStatus.BLOCKED, "waypointIndex": 0,
                            "waypointCount": 2, "waypoints": [], "message": "", "patrol": False, "lap": 0})

    assert client.get("/api/missions/1/logs").get_json()["status"] == MissionRecordStatus.FINISHED


def test_a_patrol_is_refused_while_a_mission_runs(client, accepting_robots):
    extensions.mission_logger.start(["go2_1"])

    response = client.post("/api/patrol/start", json={"robots": CHECKPOINTS})

    assert response.status_code == MISSION_REFUSED_CODE
    assert accepting_robots == []


def test_a_patrolling_robot_is_stopped_with_the_mission():
    robots = RobotClient("localhost", 9090, ["go2_1"])

    trajectory = robots.record_trajectory("go2_1", {"status": 1, "patrol": True, "lap": 1})

    assert trajectory["patrol"] is True
    assert robots.is_following_trajectory("go2_1") is False


# --- Snapshots ---


def test_a_snapshot_is_kept_with_its_mission_robot_checkpoint_lap_and_time(client, patrol, emitted):
    emit_patrol_snapshot("go2_1", snapshot_message(checkpoint=1, lap=2, image=raw_image()))

    snapshots = client.get("/api/missions/1/snapshots").get_json()["snapshots"]
    assert len(snapshots) == 1
    snapshot = snapshots[0]
    assert {key: snapshot[key] for key in ("id", "missionId", "robot", "checkpoint", "checkpointCount", "lap")} == {
        "id": 1, "missionId": 1, "robot": "go2_1", "checkpoint": 1, "checkpointCount": 2, "lap": 2}
    assert snapshot["position"] == {"x": 1.0, "y": 2.0}
    assert snapshot["at"].endswith("+00:00")
    assert snapshot["image"] == "/api/missions/1/snapshots/1/image"
    assert (SocketEvent.PATROL_SNAPSHOT, snapshot) in emitted


def test_a_snapshots_picture_is_served_as_jpeg(client, patrol):
    emit_patrol_snapshot("go2_1", snapshot_message(image=raw_image()))

    response = client.get("/api/missions/1/snapshots/1/image")

    assert response.status_code == OK_CODE
    assert response.mimetype == "image/jpeg"
    assert decoded(response.data).size == (2, 1)


def test_snapshots_are_numbered_in_their_mission(client, patrol):
    for checkpoint in (0, 1, 0):
        emit_patrol_snapshot("go2_1", snapshot_message(checkpoint=checkpoint, image=raw_image()))

    snapshots = client.get("/api/patrol").get_json()["patrol"]["snapshots"]
    assert [(snapshot["id"], snapshot["checkpoint"]) for snapshot in snapshots] == [(1, 0), (2, 1), (3, 0)]


def test_a_snapshot_without_a_picture_is_still_recorded(client, patrol):
    emit_patrol_snapshot("go2_1", snapshot_message())

    snapshot = client.get("/api/missions/1/snapshots").get_json()["snapshots"][0]
    assert snapshot["hasImage"] is False
    assert snapshot["image"] is None
    assert client.get("/api/missions/1/snapshots/1/image").status_code == NOT_FOUND_CODE


def test_a_snapshot_outside_a_patrol_is_dropped(client, emitted):
    emit_patrol_snapshot("go2_1", snapshot_message(image=raw_image()))

    assert emitted == []
    assert client.get("/api/patrol").get_json()["patrol"] is None


def test_an_unknown_missions_snapshots_are_not_found(client):
    assert client.get("/api/missions/7/snapshots").status_code == NOT_FOUND_CODE


# --- Checkpoints from the configuration file ---


def write_config(tmp_path, monkeypatch, content):
    path = tmp_path / "patrol.json"
    path.write_text(content if isinstance(content, str) else json.dumps(content))
    monkeypatch.setattr(api_routes, "PATROL_CONFIG_PATH", str(path))


def test_the_configured_checkpoints_are_served_for_the_known_robots(client, tmp_path, monkeypatch):
    write_config(tmp_path, monkeypatch, {"robots": {**CHECKPOINTS, "go2_9": CHECKPOINTS["go2_1"]}})

    response = client.get("/api/patrol/checkpoints")

    assert response.status_code == OK_CODE
    assert response.get_json() == {"robots": CHECKPOINTS}


def test_a_missing_configuration_is_not_found(client, tmp_path, monkeypatch):
    monkeypatch.setattr(api_routes, "PATROL_CONFIG_PATH", str(tmp_path / "none.json"))

    assert client.get("/api/patrol/checkpoints").status_code == NOT_FOUND_CODE


@pytest.mark.parametrize("content", ["{", {"robots": {"go2_1": [{"x": 1.0, "y": 2.0}]}}])
def test_a_broken_configuration_says_what_is_wrong(client, tmp_path, monkeypatch, content):
    write_config(tmp_path, monkeypatch, content)

    response = client.get("/api/patrol/checkpoints")

    assert response.status_code == SERVER_ERROR_CODE
    assert "patrol.json" in response.get_json()["message"]


def test_the_shipped_configuration_is_valid(client):
    assert client.get("/api/patrol/checkpoints").status_code == OK_CODE


# --- Robot client ---


def test_start_patrol_sends_the_checkpoints_in_the_map_plane(monkeypatch):
    robots = RobotClient("localhost", 9090, ["go2_1"])
    requests = []
    monkeypatch.setattr(robots, "_call", lambda service, request, _: requests.append((service.name, request))
                        or (True, "ok"))

    robots.start_patrol("go2_1", CHECKPOINTS["go2_1"])

    assert requests == [("/go2_1/start_patrol", {
        "robot_id": "go2_1",
        "checkpoints": [{"x": 1.0, "y": 2.0, "z": 0.0}, {"x": 3.0, "y": 2.0, "z": 0.0}]})]


def test_snapshots_are_subscribed_to_reliably(monkeypatch):
    robots = RobotClient("localhost", 9090, ["go2_1"])
    sent = []
    monkeypatch.setattr(robots._ros, "send_on_ready", sent.append)

    robots._robots["go2_1"].snapshot.subscribe(lambda _: None)

    assert [message["qos"]["reliability"] for message in sent if message["op"] == "subscribe"] == ["reliable"]


def test_a_patrols_lap_reaches_the_dashboard():
    robots = RobotClient("localhost", 9090, ["go2_1"])

    trajectory = robots.record_trajectory("go2_1", {"status": 1, "current_waypoint": 1, "waypoint_count": 2,
                                                    "waypoints": [], "message": "", "patrol": True, "lap": 4})

    assert (trajectory["patrol"], trajectory["lap"]) == (True, 4)


def test_the_app_serves_the_patrol_routes():
    rules = {rule.rule for rule in app.url_map.iter_rules()}

    assert {"/api/patrol", "/api/patrol/start", "/api/patrol/stop", "/api/patrol/checkpoints",
            "/api/missions/<int:mission_id>/snapshots",
            "/api/missions/<int:mission_id>/snapshots/<int:snapshot_id>/image"} <= rules
