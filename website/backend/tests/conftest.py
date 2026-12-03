"""Fixtures shared by the backend tests.

main.py monkey patches the standard library through eventlet at import time,
so it is imported once here, at collection, rather than inside each test.
"""

import pytest
from tinydb import TinyDB
from tinydb.storages import MemoryStorage

from main import app as flask_app

import extensions
import socket_events
from constants.geofence import GEOFENCE_TABLE
from constants.mission import MISSIONS_TABLE
from constants.safety_alert import ALERTS_TABLE
from debug_log import DebugLogStore
from patrol_snapshots import SnapshotStore


@pytest.fixture(autouse=True)
def empty_mission_store(monkeypatch, tmp_path):
    """An in-memory store for each test, so that none of them writes to data/missions.json or data/debug_logs."""
    monkeypatch.setattr(extensions.mission_logger, "_missions", TinyDB(storage=MemoryStorage).table(MISSIONS_TABLE))
    monkeypatch.setattr(extensions.mission_logger, "_debug_logs", DebugLogStore(str(tmp_path / "debug_logs")))
    monkeypatch.setattr(extensions.mission_logger, "_open_missions", {})
    monkeypatch.setattr(extensions.mission_logger, "_latest_map", None)
    monkeypatch.setattr(extensions.mission_logger, "_odometers", {})
    monkeypatch.setattr(extensions.mission_logger, "_semantic_objects", [])
    monkeypatch.setattr(extensions.robot_client, "_semantic_by_robot", {})
    monkeypatch.setattr(extensions.robot_client, "_semantic_objects", [])
    monkeypatch.setattr(extensions.robot_client, "_mission_distances", {})


@pytest.fixture(autouse=True)
def no_map(monkeypatch):
    """No robot has sent a map yet, whatever an earlier test emitted."""
    monkeypatch.setattr(socket_events, "latest_map", None)


@pytest.fixture(autouse=True)
def empty_alert_store(monkeypatch):
    """The same for the alerts: none of the tests writes to data/alerts.json."""
    monkeypatch.setattr(extensions.alert_logger, "_alerts", TinyDB(storage=MemoryStorage).table(ALERTS_TABLE))


@pytest.fixture(autouse=True)
def empty_geofence_store(monkeypatch):
    """No zone at first, and none written to data/geofence.json."""
    monkeypatch.setattr(extensions.geofence, "_table", TinyDB(storage=MemoryStorage).table(GEOFENCE_TABLE))
    monkeypatch.setattr(extensions.geofence, "_zone", None)


@pytest.fixture(autouse=True)
def empty_snapshot_store(monkeypatch, tmp_path):
    """Patrol photos go to a folder of the test's own, never to data/snapshots."""
    store = SnapshotStore(str(tmp_path / "snapshots"))
    monkeypatch.setattr(extensions, "snapshot_store", store)
    monkeypatch.setattr("api_routes.snapshot_store", store)
    monkeypatch.setattr("socket_events.snapshot_store", store)
    return store


@pytest.fixture
def client():
    """A Flask test client. No server, no socket, no eventlet hub."""
    with flask_app.test_client() as test_client:
        yield test_client
