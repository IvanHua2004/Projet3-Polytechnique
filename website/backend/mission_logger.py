# Stores each mission and the robot state events it went through in a TinyDB database

import threading
from datetime import UTC, datetime

from tinydb import TinyDB
from tinydb.operations import add

from constants.mission import MISSION_DB_PATH, MISSIONS_TABLE


def _now():
    # With its offset, so the dashboard can show it in local time: the backend's container runs in UTC.
    return datetime.now(UTC).isoformat(timespec="seconds")


class MissionLogger:

    def __init__(self, db_path=MISSION_DB_PATH):
        self._missions = TinyDB(db_path, create_dirs=True, indent=2).table(MISSIONS_TABLE)
        self._current_id = None
        # TinyDB is not thread-safe.
        self._lock = threading.Lock()

    def start(self):
        with self._lock:
            self._current_id = self._missions.insert({"started_at": _now(), "events": []})

    def stop(self):
        with self._lock:
            self._current_id = None

    def log(self, robot_id, event):
        with self._lock:
            if self._current_id is None:
                return
            entry = {"robot": robot_id, "event": event, "at": _now()}
            self._missions.update(add("events", [entry]), doc_ids=[self._current_id])

    def missions(self, limit=None):
        """Return the most recent missions first, without their events."""
        with self._lock:
            documents = self._missions.all()
        newest_first = sorted(documents, key=lambda document: document.doc_id, reverse=True)
        return [{"id": document.doc_id,
                 "startedAt": document["started_at"],
                 "eventCount": len(document["events"])}
                for document in newest_first[:limit]]

    def count(self):
        with self._lock:
            return len(self._missions)

    def mission(self, mission_id):
        """Return a mission with all its events, or None if there is no such mission."""
        with self._lock:
            document = self._missions.get(doc_id=mission_id)
        if document is None:
            return None
        return {"id": mission_id, "startedAt": document["started_at"], "events": document["events"]}
