"""Fixtures shared by the backend tests.

main.py monkey patches the standard library through eventlet at import time,
so it is imported once here, at collection, rather than inside each test.
"""

import pytest
from tinydb import TinyDB
from tinydb.storages import MemoryStorage

from main import app as flask_app

import extensions
from constants.mission import MISSIONS_TABLE
from constants.server import DEFAULT_BATTERY_THRESHOLD


@pytest.fixture(autouse=True)
def empty_mission_store(monkeypatch):
    """An in-memory store for each test, so that none of them writes to data/missions.json."""
    monkeypatch.setattr(extensions.mission_logger, "_missions", TinyDB(storage=MemoryStorage).table(MISSIONS_TABLE))
    monkeypatch.setattr(extensions.mission_logger, "_current_id", None)
    monkeypatch.setattr(extensions.mission_logger, "_latest_map", None)
    monkeypatch.setattr(extensions.robot_client, "_mission_distances", {})
    monkeypatch.setattr(extensions.robot_client, "battery_threshold", DEFAULT_BATTERY_THRESHOLD)


@pytest.fixture
def client():
    """A Flask test client. No server, no socket, no eventlet hub."""
    with flask_app.test_client() as test_client:
        yield test_client
