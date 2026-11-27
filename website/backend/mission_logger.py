# Stores each mission and the robot state events it went through in a TinyDB database

import math
import threading
import time
from collections import deque
from datetime import UTC, datetime

from tinydb import TinyDB
from tinydb.operations import add

from constants.mission import (
    DEFAULT_MISSION_SORT,
    MIN_STEP_M,
    MISSION_DB_PATH,
    MISSIONS_TABLE,
    RECENT_EVENTS_KEPT,
    TELEMETRY_PERIOD_SEC,
)
from constants.mission_record_status import MissionRecordStatus
from constants.safety_alert import ALERT_EVENT_PREFIX
from constants.robot_state import MISSION_END_STATES, RobotState


def _now():
    # With its offset, so the dashboard can show it in local time: the backend's container runs in UTC.
    return datetime.now(UTC).isoformat(timespec="seconds")


def _total(distances):
    return None if not distances else round(sum(distances.values()), 2)


def _robots(document):
    return document.get("robots") or sorted({event["robot"] for event in document["events"]})


def _last_events(document):
    last = {}
    for event in document["events"]:
        # An alert is not a state: the robot is still in the one before it.
        if not event["event"].startswith(ALERT_EVENT_PREFIX):
            last[event["robot"]] = event["event"]
    return last


_SORT_KEYS = {
    "date": lambda document: document["started_at"],
    "duration": lambda document: document.get("duration"),
    "robots": lambda document: (len(_robots(document)), _robots(document)),
    "distance": lambda document: _total(document.get("distances")),
}


class MissionLogger:

    def __init__(self, db_path=MISSION_DB_PATH):
        self._missions = TinyDB(db_path, create_dirs=True, indent=2).table(MISSIONS_TABLE)
        self._current_id = None
        self._running_robots = set()
        # Robots report their first states just before their answer to the start: start() copies them from here.
        self._recent = deque(maxlen=RECENT_EVENTS_KEPT)
        self._latest_map = None
        # Per running robot: where it was last counted, how far it has gone, its battery, when it was last saved.
        self._odometers = {}
        self._distances = {}
        self._started = 0.0
        # TinyDB is not thread-safe.
        self._lock = threading.Lock()

    def start(self, robot_ids, since=None):
        """Open a mission, with the states those robots reported since `since` (time.monotonic()); return its id."""
        with self._lock:
            mission_id = self._missions.insert(
                {"started_at": _now(), "robots": sorted(robot_ids), "events": [], "telemetry": []})
            self._current_id = mission_id
            self._started = time.monotonic()
            self._running_robots = set(robot_ids)
            self._latest_map = None
            self._odometers = {}
            self._distances = {}
            if since is not None:
                for arrived_at, entry, distance in self._recent:
                    if arrived_at >= since:
                        self._record(entry, distance)
            return mission_id

    def running_robots(self):
        """The robots still in the mission running; empty when no mission is."""
        with self._lock:
            return set(self._running_robots) if self._current_id is not None else set()

    def log(self, robot_id, event, distance=None, **details):
        """Record an event and its details (a reason, a position); return whether it went into the mission running."""
        with self._lock:
            entry = {"robot": robot_id, "event": event, "at": _now(), **details}
            self._recent.append((time.monotonic(), entry, distance))
            return self._record(entry, distance)

    def track(self, robot_id, battery, position):
        """Follow a robot in the mission: its battery and the distance it covered are saved every few seconds.

        `position` is its (x, y) in metres, or None while the robot has no pose.
        """
        with self._lock:
            if self._current_id is None or robot_id not in self._running_robots:
                return
            odometer = self._odometers.setdefault(
                robot_id, {"position": None, "distance": 0.0, "battery": None, "saved_at": None})
            if position is not None:
                if odometer["position"] is None:
                    odometer["position"] = position
                else:
                    step = math.dist(odometer["position"], position)
                    if step >= MIN_STEP_M:
                        odometer["distance"] += step
                        odometer["position"] = position
            if battery is not None:
                odometer["battery"] = battery
            now = time.monotonic()
            if odometer["saved_at"] is None or now - odometer["saved_at"] >= TELEMETRY_PERIOD_SEC:
                self._save_sample(robot_id, now)

    def _save_sample(self, robot_id, now):
        odometer = self._odometers.get(robot_id)
        if odometer is None or odometer["battery"] is None:
            return
        odometer["saved_at"] = now
        sample = {"robot": robot_id, "at": _now(), "battery": round(float(odometer["battery"]), 1),
                  "distance": round(odometer["distance"], 2)}
        self._missions.update(add("telemetry", [sample]), doc_ids=[self._current_id])

    def update_map(self, latest_map):
        """Keep the last map the robots sent: a mission saves it when it ends."""
        with self._lock:
            self._latest_map = latest_map

    def _record(self, entry, distance=None):
        if self._current_id is None or entry["robot"] not in self._running_robots:
            return False
        self._missions.update(add("events", [entry]), doc_ids=[self._current_id])
        # A robot can end its mission on its own: the mission is over once the last one has.
        if entry["event"] in MISSION_END_STATES:
            # Where the robot ended, whatever the time since its last sample.
            self._save_sample(entry["robot"], time.monotonic())
            self._odometers.pop(entry["robot"], None)
            self._running_robots.discard(entry["robot"])
            if distance is not None:
                self._distances[entry["robot"]] = round(distance, 2)
            if not self._running_robots:
                closing = {"ended_at": _now(), "duration": round(time.monotonic() - self._started)}
                if self._latest_map is not None:
                    closing["map"] = self._latest_map
                if self._distances:
                    closing["distances"] = self._distances
                self._missions.update(closing, doc_ids=[self._current_id])
                self._current_id = None
        return True

    def _status(self, document):
        last = _last_events(document)
        robots = _robots(document)
        if document.doc_id == self._current_id:
            if all(last.get(robot) in (None, RobotState.STARTING) for robot in robots):
                return MissionRecordStatus.STARTING
            return MissionRecordStatus.IN_PROGRESS
        if not robots or any(last.get(robot) not in MISSION_END_STATES for robot in robots):
            return MissionRecordStatus.INTERRUPTED
        if any(last[robot] == RobotState.ERROR for robot in robots):
            return MissionRecordStatus.FAILED
        return MissionRecordStatus.FINISHED

    def missions(self, limit=None, sort=DEFAULT_MISSION_SORT, descending=True):
        """Return the missions sorted by one attribute, without their events. Missions without it come last."""
        with self._lock:
            documents = self._missions.all()
            statuses = {document.doc_id: self._status(document) for document in documents}
        key = _SORT_KEYS[sort]
        known = [document for document in documents if key(document) is not None]
        unknown = [document for document in documents if key(document) is None]
        ordered = sorted(known, key=lambda document: (key(document), document.doc_id), reverse=descending)
        ordered += sorted(unknown, key=lambda document: document.doc_id, reverse=True)
        return [{"id": document.doc_id,
                 "startedAt": document["started_at"],
                 "eventCount": len(document["events"]),
                 "distance": _total(document.get("distances")),
                 "duration": document.get("duration"),
                 "robots": _robots(document),
                 "status": statuses[document.doc_id]}
                for document in ordered[:limit]]

    def documents(self):
        """Return every mission as stored, oldest first, each with its id."""
        with self._lock:
            documents = self._missions.all()
        return [{"id": document.doc_id, **document} for document in sorted(documents, key=lambda d: d.doc_id)]

    def count(self):
        with self._lock:
            return len(self._missions)

    def mission(self, mission_id):
        """Return a mission with all its events, or None if there is no such mission."""
        with self._lock:
            document = self._missions.get(doc_id=mission_id)
            status = None if document is None else self._status(document)
        if document is None:
            return None
        return {"id": mission_id, "startedAt": document["started_at"], "events": document["events"],
                "distances": document.get("distances", {}), "duration": document.get("duration"),
                "robots": _robots(document), "status": status}

    def mission_map(self, mission_id):
        """Return the map saved at the end of a mission, or None if there is no such mission or it has none."""
        with self._lock:
            document = self._missions.get(doc_id=mission_id)
        return None if document is None else document.get("map")
