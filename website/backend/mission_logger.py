# Stores each mission and the robot state events it went through in a TinyDB database

import math
import os
import threading
import time
from collections import deque
from collections.abc import Iterable
from datetime import UTC, datetime

from tinydb import TinyDB
from tinydb.table import Document
from tinydb.operations import add

from constants.mission import (
    DEBUG_LOG_FOLDER,
    DEFAULT_MISSION_SORT,
    MIN_STEP_M,
    MISSION_DB_PATH,
    MISSIONS_TABLE,
    RECENT_EVENTS_KEPT,
    TELEMETRY_PERIOD_SEC,
    MissionDeletion,
    MissionKind,
)
from constants.mission_record_status import MissionRecordStatus
from constants.safety_alert import ALERT_EVENT_PREFIX
from constants.robot_state import MISSION_END_STATES, RobotState
from constants.trajectory import TRAJECTORY_BLOCKED_EVENT
from debug_log import DebugLogStore


def _now(timespec="seconds"):
    # With its offset, so the dashboard can show it in local time: the backend's container runs in UTC.
    return datetime.now(UTC).isoformat(timespec=timespec)


def _total(distances):
    return None if not distances else round(sum(distances.values()), 2)


def _robots(document):
    return document.get("robots") or sorted({event["robot"] for event in document["events"]})


def _append(field, value):
    """A TinyDB update adding value to a list field, which the document may not have yet."""
    def transform(document):
        document[field] = [*document.get(field, []), value]
    return transform


def _is_mission(document: dict) -> bool:
    """Older databases also hold manual trajectories, which are no longer missions."""
    return document.get("kind", MissionKind.EXPLORATION) in list(MissionKind)


def _last_events(document):
    last = {}
    for event in document["events"]:
        # An alert is not a state: the robot is still in the one before it.
        if not event["event"].startswith(ALERT_EVENT_PREFIX) and event["event"] != TRAJECTORY_BLOCKED_EVENT:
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
        # Next to the database, which a test puts in a folder of its own.
        self._debug_logs = DebugLogStore(os.path.join(os.path.dirname(db_path), DEBUG_LOG_FOLDER))
        # Several missions can run at once, such as explorations started on different robots.
        self._open_missions = {}
        # Robots report their first states just before their answer to the start: start() copies them from here.
        self._recent = deque(maxlen=RECENT_EVENTS_KEPT)
        self._latest_map = None
        self._semantic_objects = []
        self._obstacles = []
        # Per running robot: where it was last counted, how far it has gone, its battery, when it was last saved.
        self._odometers = {}
        # Each robot's latest patrol: once deleted, no older one takes its place.
        self._last_patrol = {}
        # TinyDB is not thread-safe.
        self._lock = threading.Lock()

    def start(self, robot_ids, since=None, kind=MissionKind.EXPLORATION, checkpoints=None):
        """Open a mission, with the states those robots reported since `since` (time.monotonic()); return its id.

        A patrol keeps each robot's `checkpoints`, a list of {x, y} by robot id, and collects its snapshots.
        """
        document = {"started_at": _now(), "kind": kind, "robots": sorted(robot_ids), "events": [], "telemetry": []}
        if checkpoints is not None:
            document["checkpoints"] = checkpoints
            document["snapshots"] = []
        with self._lock:
            mission_id = self._missions.insert(document)
            # TinyDB gives the id of the last mission again once it is deleted: none of its log may stay.
            self._debug_logs.remove(mission_id)
            for open_mission in self._open_missions.values():
                open_mission["robots"].difference_update(robot_ids)
            for previous_id in [key for key, value in self._open_missions.items() if not value["robots"]]:
                self._close(previous_id)
            if kind == MissionKind.PATROL:
                self._last_patrol.update(dict.fromkeys(robot_ids, mission_id))
            # robots empties as each one finishes; team keeps who took part.
            self._open_missions[mission_id] = {
                "robots": set(robot_ids), "team": frozenset(robot_ids), "started": time.monotonic(),
                "distances": {}}
            for robot_id in robot_ids:
                self._odometers.pop(robot_id, None)
            # A patrol maps nothing, so it keeps the map and the objects already found.
            if kind == MissionKind.EXPLORATION:
                self._latest_map = None
                self._semantic_objects = []
            if since is not None:
                for arrived_at, entry, distance in self._recent:
                    if arrived_at >= since and entry["robot"] in robot_ids:
                        self._record(entry, distance)
            return mission_id

    def interrupt(self) -> None:
        """Close every running mission, as its robots are about to be gone."""
        with self._lock:
            for mission_id in list(self._open_missions):
                self._close(mission_id)
            self._odometers = {}

    def running_robots(self):
        """The robots still in a mission running, whatever its kind; empty when none is."""
        with self._lock:
            return set().union(*(mission["robots"] for mission in self._open_missions.values()))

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
            if self._mission_of(robot_id) is None:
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
        mission_id = self._mission_of(robot_id)
        if odometer is None or odometer["battery"] is None or mission_id is None:
            return
        odometer["saved_at"] = now
        sample = {"robot": robot_id, "at": _now(), "battery": round(float(odometer["battery"]), 1),
                  "distance": round(odometer["distance"], 2)}
        self._missions.update(add("telemetry", [sample]), doc_ids=[mission_id])

    def record_status(self, reports):
        """Save one round of the 1 Hz debug log (R.C.1): each robot's report goes with its running mission.

        A report is a robot's status as RobotClient.status_reports() gives it. Returns the samples saved, by
        mission id, for the pages showing those missions' logs live.
        """
        at = _now("milliseconds")
        with self._lock:
            by_mission = {}
            for report in reports:
                mission_id = self._mission_of(report["robot"])
                if mission_id is not None:
                    by_mission.setdefault(mission_id, []).append({"at": at, **report})
            for mission_id, samples in by_mission.items():
                self._debug_logs.append(mission_id, samples)
        return by_mission

    def debug_log(self, mission_id, robot_id=None):
        """Return a mission's 1 Hz debug log, oldest first, of one robot or all; None if there is no such mission."""
        with self._lock:
            if self._document(mission_id) is None:
                return None
            samples = self._debug_logs.read(mission_id)
        return samples if robot_id is None else [sample for sample in samples if sample["robot"] == robot_id]

    def update_map(self, latest_map):
        """Keep the last map the robots sent: a mission saves it when it ends."""
        with self._lock:
            self._latest_map = latest_map

    def update_semantic_objects(self, objects):
        with self._lock:
            self._semantic_objects = list(objects)

    def update_obstacles(self, placed_obstacles: list[dict]) -> None:
        with self._lock:
            self._obstacles = [dict(obstacle) for obstacle in placed_obstacles]

    def _mission_of(self, robot_id):
        return next((mission_id for mission_id, mission in self._open_missions.items()
                     if robot_id in mission["robots"]), None)

    def _record(self, entry, distance=None):
        mission_id = self._mission_of(entry["robot"])
        if mission_id is None:
            return False
        self._missions.update(add("events", [entry]), doc_ids=[mission_id])
        # A robot can end its mission on its own: the mission is over once the last one has.
        if entry["event"] in MISSION_END_STATES:
            self._leave(mission_id, entry["robot"], distance)
        return True

    def drop(self, robot_id, distance=None):
        """End robot_id's part in its running mission whatever its last state; return whether it had one."""
        with self._lock:
            mission_id = self._mission_of(robot_id)
            if mission_id is None:
                return False
            self._leave(mission_id, robot_id, distance)
            return True

    def _leave(self, mission_id, robot_id, distance=None):
        # Where the robot ended, whatever the time since its last sample.
        self._save_sample(robot_id, time.monotonic())
        self._odometers.pop(robot_id, None)
        mission = self._open_missions[mission_id]
        mission["robots"].discard(robot_id)
        if distance is not None:
            mission["distances"][robot_id] = round(distance, 2)
        if not mission["robots"]:
            self._close(mission_id)

    def _close(self, mission_id):
        mission = self._open_missions.pop(mission_id)
        closing = {"ended_at": _now(), "duration": round(time.monotonic() - mission["started"])}
        if self._latest_map is not None:
            closing["map"] = self._latest_map
        # Only what this mission's robots found: another mission may run alongside.
        found = [obj for obj in self._semantic_objects
                 if mission["team"] & set(obj["detectedBy"].split(", "))]
        if found:
            closing["semantic_objects"] = found
        if self._obstacles:
            closing["obstacles"] = [dict(obstacle) for obstacle in self._obstacles]
        if mission["distances"]:
            closing["distances"] = mission["distances"]
        self._missions.update(closing, doc_ids=[mission_id])

    def log_blocked_patrol(self, robot_id):
        with self._lock:
            mission_id = self._mission_of(robot_id) or self._latest_patrol_of(robot_id)
            if mission_id is None:
                return False
            document = self._missions.get(doc_id=mission_id)
            if document.get("kind") != MissionKind.PATROL or any(
                    event["event"] == TRAJECTORY_BLOCKED_EVENT and event["robot"] == robot_id
                    for event in document["events"]):
                return False
            entry = {"robot": robot_id, "event": TRAJECTORY_BLOCKED_EVENT, "at": _now()}
            self._missions.update(add("events", [entry]), doc_ids=[mission_id])
            return True

    def _latest_patrol_of(self, robot_id):
        if robot_id in self._last_patrol:
            mission_id = self._last_patrol[robot_id]
            return mission_id if self._missions.contains(doc_id=mission_id) else None
        missions = [document.doc_id for document in self._missions.all()
                    if document.get("kind") == MissionKind.PATROL and robot_id in _robots(document)]
        return max(missions, default=None)

    def _documents(self) -> list[Document]:
        return [document for document in self._missions.all() if _is_mission(document)]

    def _document(self, mission_id: int) -> Document | None:
        document = self._missions.get(doc_id=mission_id)
        return document if document is not None and _is_mission(document) else None

    def add_snapshot(self, robot_id, checkpoint, checkpoint_count, lap, position, has_image):
        """Record a photo a robot took at a checkpoint of the patrol it is in (R.F.29).

        Return the mission's id and the snapshot as stored, with its id in the mission; None when the robot is
        in no patrol, as when the photo arrives after the patrol was stopped.
        """
        with self._lock:
            mission_id = self._mission_of(robot_id)
            if mission_id is None:
                return None
            document = self._missions.get(doc_id=mission_id)
            if document.get("kind") != MissionKind.PATROL:
                return None
            snapshot = {"id": len(document.get("snapshots", [])) + 1, "robot": robot_id,
                        "checkpoint": checkpoint, "checkpointCount": checkpoint_count, "lap": lap,
                        "at": _now(), "position": position, "hasImage": has_image}
            self._missions.update(_append("snapshots", snapshot), doc_ids=[mission_id])
            return mission_id, snapshot

    def snapshots(self, mission_id):
        """Return a mission's snapshots in the order they were taken, or None if there is no such mission."""
        with self._lock:
            document = self._missions.get(doc_id=mission_id)
        return None if document is None else document.get("snapshots", [])

    def latest_patrol(self):
        """Return the running patrol, or the last one, with its checkpoints and snapshots; None if there was none."""
        with self._lock:
            patrols = [document for document in self._missions.all() if document.get("kind") == MissionKind.PATROL]
            if not patrols:
                return None
            document = max(patrols, key=lambda patrol: patrol.doc_id)
            running = document.doc_id in self._open_missions
        return {"id": document.doc_id, "startedAt": document["started_at"], "running": running,
                "robots": _robots(document), "checkpoints": document.get("checkpoints", {}),
                "snapshots": document.get("snapshots", [])}

    def _status(self, document):
        last = _last_events(document)
        robots = _robots(document)
        if document.doc_id in self._open_missions:
            if all(last.get(robot) in (None, RobotState.STARTING) for robot in robots):
                return MissionRecordStatus.STARTING
            return MissionRecordStatus.IN_PROGRESS
        if not robots or any(last.get(robot) not in MISSION_END_STATES for robot in robots):
            return MissionRecordStatus.INTERRUPTED
        if any(last[robot] == RobotState.ERROR for robot in robots) or any(
                event["event"] == TRAJECTORY_BLOCKED_EVENT for event in document["events"]):
            return MissionRecordStatus.FAILED
        return MissionRecordStatus.FINISHED

    def missions(self, limit=None, sort=DEFAULT_MISSION_SORT, descending=True, offset=0):
        """Return the missions sorted by one attribute, without their events. Missions without it come last."""
        with self._lock:
            documents = self._documents()
            statuses = {document.doc_id: self._status(document) for document in documents}
        key = _SORT_KEYS[sort]
        known = [document for document in documents if key(document) is not None]
        unknown = [document for document in documents if key(document) is None]
        ordered = sorted(known, key=lambda document: (key(document), document.doc_id), reverse=descending)
        ordered += sorted(unknown, key=lambda document: document.doc_id, reverse=True)
        end = None if limit is None else offset + limit
        return [{"id": document.doc_id,
                 "startedAt": document["started_at"],
                 "kind": document.get("kind", MissionKind.EXPLORATION),
                 "eventCount": len(document["events"]),
                 "distance": _total(document.get("distances")),
                 "duration": document.get("duration"),
                 "robots": _robots(document),
                 "status": statuses[document.doc_id]}
                for document in ordered[offset:end]]

    def documents(self):
        """Return every mission as stored, oldest first, each with its id."""
        with self._lock:
            documents = self._documents()
        return [{"id": document.doc_id, **document} for document in sorted(documents, key=lambda d: d.doc_id)]

    def count(self):
        with self._lock:
            return len(self._documents())

    def mission(self, mission_id):
        """Return a mission with all its events, or None if there is no such mission."""
        with self._lock:
            document = self._document(mission_id)
            status = None if document is None else self._status(document)
        if document is None:
            return None
        return {"id": mission_id, "startedAt": document["started_at"], "events": document["events"],
                "kind": document.get("kind", MissionKind.EXPLORATION),
                "distances": document.get("distances", {}), "duration": document.get("duration"),
                "robots": _robots(document), "status": status,
                "semanticObjects": document.get("semantic_objects", [])}

    def delete(self, mission_id):
        """Delete a mission that is over: a running one is kept."""
        with self._lock:
            if mission_id in self._open_missions:
                return MissionDeletion.RUNNING
            if self._document(mission_id) is None:
                return MissionDeletion.MISSING
            self._missions.remove(doc_ids=[mission_id])
            self._debug_logs.remove(mission_id)
            return MissionDeletion.DELETED

    def delete_finished(self, mission_ids: Iterable[int] | None = None) -> int:
        """Delete every mission that is over, or those of mission_ids; return how many."""
        with self._lock:
            if mission_ids is None:
                chosen = self._documents()
            else:
                chosen = [self._document(mission_id) for mission_id in set(mission_ids)]
            over = [document.doc_id for document in chosen
                    if document is not None and document.doc_id not in self._open_missions]
            if over:
                self._missions.remove(doc_ids=over)
                for mission_id in over:
                    self._debug_logs.remove(mission_id)
            return len(over)

    def mission_map(self, mission_id):
        """Return the map saved at the end of a mission, or None if there is no such mission or it has none."""
        with self._lock:
            document = self._document(mission_id)
        return None if document is None else document.get("map")

    def mission_map_bundle(self, mission_id: int) -> tuple[dict, list[dict], list[dict]] | None:
        """Return (map, semantic_objects, obstacles) saved for a mission, or None if it has no map."""
        with self._lock:
            document = self._document(mission_id)
        if document is None or document.get("map") is None:
            return None
        return (
            document["map"],
            list(document.get("semantic_objects", [])),
            list(document.get("obstacles", [])),
        )
