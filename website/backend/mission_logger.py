"""Persist each mission and its robot state events in a TinyDB database."""

import threading
import time
from collections import deque
from collections.abc import Callable
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from tinydb import TinyDB
from tinydb.operations import add

from constants.mission import DEFAULT_MISSION_SORT, MISSION_DB_PATH, MISSIONS_TABLE, RECENT_EVENTS_KEPT
from constants.mission_record_status import MissionRecordStatus
from constants.robot_state import MISSION_END_STATES, RobotState
from constants.robot_types import RobotId, RobotIds


def _now() -> str:
    # With its offset, so the dashboard can show it in local time: the backend's container runs in UTC.
    return datetime.now(UTC).isoformat(timespec="seconds")


def _total(distances: dict[str, float] | None) -> float | None:
    return None if not distances else round(sum(distances.values()), 2)


def _robots(document: dict[str, Any]) -> list[str]:
    return document.get("robots") or sorted({event["robot"] for event in document["events"]})


def _last_events(document: dict[str, Any]) -> dict[str, str]:
    last: dict[str, str] = {}
    for event in document["events"]:
        last[event["robot"]] = event["event"]
    return last


_SORT_KEYS: dict[str, Callable[[dict[str, Any]], Any]] = {
    "date": lambda document: document["started_at"],
    "duration": lambda document: document.get("duration"),
    "robots": lambda document: (len(_robots(document)), _robots(document)),
    "distance": lambda document: _total(document.get("distances")),
}


class MissionLogger:
    """Thread-safe TinyDB store for mission lifecycle events, distances, and maps."""

    def __init__(self, db_path: str | Path = MISSION_DB_PATH) -> None:
        self._db = TinyDB(db_path, create_dirs=True, indent=2)
        self._missions = self._db.table(MISSIONS_TABLE)
        self._current_id: int | None = None
        self._running_robots: set[RobotId] = set()
        # Robots report their first states just before their answer to the start: start() copies them from here.
        self._recent: deque[tuple[float, dict[str, Any], float | None]] = deque(maxlen=RECENT_EVENTS_KEPT)
        self._latest_map: dict[str, Any] | None = None
        self._distances: dict[RobotId, float] = {}
        self._started = 0.0
        # TinyDB is not thread-safe.
        self._lock = threading.Lock()

    def close(self) -> None:
        """Close the underlying TinyDB handle."""
        with self._lock:
            self._db.close()

    def start(self, robot_ids: RobotIds, since: float | None = None) -> int:
        """Open a mission and backfill recent robot states reported since `since`.

        Args:
            robot_ids: Identifiers of robots participating in the mission.
            since: Optional monotonic timestamp used to replay early events.

        Returns:
            Newly created mission document ID.
        """
        with self._lock:
            mission_id = self._missions.insert(
                {"started_at": _now(), "robots": sorted(robot_ids), "events": []}
            )
            self._current_id = mission_id
            self._started = time.monotonic()
            self._running_robots = set(robot_ids)
            self._latest_map = None
            self._distances = {}
            if since is not None:
                for arrived_at, entry, distance in self._recent:
                    if arrived_at >= since:
                        self._record(entry, distance)
            return mission_id

    def log(self, robot_id: RobotId, event: str, distance: float | None = None) -> bool:
        """Record a robot state event and return whether it belonged to an active mission."""
        with self._lock:
            entry = {"robot": robot_id, "event": event, "at": _now()}
            self._recent.append((time.monotonic(), entry, distance))
            return self._record(entry, distance)

    def update_map(self, latest_map: dict[str, Any]) -> None:
        """Keep the last map the robots sent: a mission saves it when it ends."""
        with self._lock:
            self._latest_map = latest_map

    def _record(self, entry: dict[str, Any], distance: float | None = None) -> bool:
        if self._current_id is None or entry["robot"] not in self._running_robots:
            return False
        self._missions.update(add("events", [entry]), doc_ids=[self._current_id])
        # A robot can end its mission on its own: the mission is over once the last one has.
        if entry["event"] in MISSION_END_STATES:
            self._running_robots.discard(entry["robot"])
            if distance is not None:
                self._distances[entry["robot"]] = round(distance, 2)
            if not self._running_robots:
                closing: dict[str, Any] = {
                    "ended_at": _now(),
                    "duration": round(time.monotonic() - self._started),
                }
                if self._latest_map is not None:
                    closing["map"] = self._latest_map
                if self._distances:
                    closing["distances"] = self._distances
                self._missions.update(closing, doc_ids=[self._current_id])
                self._current_id = None
        return True

    def _status(self, document: Any) -> MissionRecordStatus:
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

    def missions(
        self,
        limit: int | None = None,
        sort: str = DEFAULT_MISSION_SORT,
        descending: bool = True,
    ) -> list[dict[str, Any]]:
        """Return missions sorted by one attribute, without their events. Missions without it come last."""
        with self._lock:
            documents = self._missions.all()
            statuses = {document.doc_id: self._status(document) for document in documents}
        key = _SORT_KEYS[sort]
        known = [document for document in documents if key(document) is not None]
        unknown = [document for document in documents if key(document) is None]
        ordered = sorted(known, key=lambda document: (key(document), document.doc_id), reverse=descending)
        ordered += sorted(unknown, key=lambda document: document.doc_id, reverse=True)
        return [
            {
                "id": document.doc_id,
                "startedAt": document["started_at"],
                "eventCount": len(document["events"]),
                "distance": _total(document.get("distances")),
                "duration": document.get("duration"),
                "robots": _robots(document),
                "status": statuses[document.doc_id],
            }
            for document in ordered[:limit]
        ]

    def count(self) -> int:
        """Return the total number of persisted missions."""
        with self._lock:
            return len(self._missions)

    def mission(self, mission_id: int) -> dict[str, Any] | None:
        """Return a mission with all its events, or None if there is no such mission."""
        with self._lock:
            document = self._missions.get(doc_id=mission_id)
            status = None if document is None else self._status(document)
        if document is None:
            return None
        return {
            "id": mission_id,
            "startedAt": document["started_at"],
            "events": document["events"],
            "distances": document.get("distances", {}),
            "duration": document.get("duration"),
            "robots": _robots(document),
            "status": status,
        }

    def mission_map(self, mission_id: int) -> dict[str, Any] | None:
        """Return the map saved at the end of a mission, or None if there is no such mission or it has none."""
        with self._lock:
            document = self._missions.get(doc_id=mission_id)
        return None if document is None else document.get("map")
