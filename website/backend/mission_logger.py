# Stores each mission and the robot state events it went through in a TinyDB database

import threading
import time
from collections import deque
from datetime import UTC, datetime

from tinydb import TinyDB
from tinydb.operations import add

from constants.mission import MISSION_DB_PATH, MISSIONS_TABLE, RECENT_EVENTS_KEPT
from constants.robot_state import MISSION_END_STATES


def _now():
    # With its offset, so the dashboard can show it in local time: the backend's container runs in UTC.
    return datetime.now(UTC).isoformat(timespec="seconds")


class MissionLogger:

    def __init__(self, db_path=MISSION_DB_PATH):
        self._missions = TinyDB(db_path, create_dirs=True, indent=2).table(MISSIONS_TABLE)
        self._current_id = None
        self._running_robots = set()
        # Robots report their first states just before their answer to the start: start() copies them from here.
        self._recent = deque(maxlen=RECENT_EVENTS_KEPT)
        self._latest_map = None
        # TinyDB is not thread-safe.
        self._lock = threading.Lock()

    def start(self, robot_ids, since=None):
        """Open a mission, with the states those robots reported since `since` (time.monotonic())."""
        with self._lock:
            self._current_id = self._missions.insert({"started_at": _now(), "events": []})
            self._running_robots = set(robot_ids)
            self._latest_map = None
            if since is not None:
                for arrived_at, entry in self._recent:
                    if arrived_at >= since:
                        self._record(entry)

    def log(self, robot_id, event):
        with self._lock:
            entry = {"robot": robot_id, "event": event, "at": _now()}
            self._recent.append((time.monotonic(), entry))
            self._record(entry)

    def update_map(self, latest_map):
        """Keep the last map the robots sent: a mission saves it when it ends."""
        with self._lock:
            self._latest_map = latest_map

    def _record(self, entry):
        if self._current_id is None or entry["robot"] not in self._running_robots:
            return
        self._missions.update(add("events", [entry]), doc_ids=[self._current_id])
        # A robot can end its mission on its own: the mission is over once the last one has.
        if entry["event"] in MISSION_END_STATES:
            self._running_robots.discard(entry["robot"])
            if not self._running_robots:
                if self._latest_map is not None:
                    self._missions.update({"map": self._latest_map}, doc_ids=[self._current_id])
                self._current_id = None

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

    def mission_map(self, mission_id):
        """Return the map saved at the end of a mission, or None if there is no such mission or it has none."""
        with self._lock:
            document = self._missions.get(doc_id=mission_id)
        return None if document is None else document.get("map")
