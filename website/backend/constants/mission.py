from enum import StrEnum

from constants.robot_types import AlgorithmId

MISSION_DB_PATH = "data/missions.json"
MISSIONS_TABLE = "missions"
RECENT_EVENTS_KEPT = 100
MISSION_SORT_ATTRIBUTES = ("date", "duration", "robots", "distance")
DEFAULT_MISSION_SORT = "date"
MISSION_SORT_ORDERS = ("asc", "desc")
DESCENDING_ORDER = "desc"
DEFAULT_ALGORITHM_ID = AlgorithmId.FRONTIER_EXPLORATION
DEFAULT_BATTERY_THRESHOLD = 30.0

# How often a robot's battery and distance are saved while it is in a mission.
TELEMETRY_PERIOD_SEC = 5.0
# A robot standing still reports a pose that jitters: shorter moves are not counted as distance.
MIN_STEP_M = 0.05


class MissionKind(StrEnum):
    EXPLORATION = "EXPLORATION"
    TRAJECTORY = "TRAJECTORY"


class MissionDeletion(StrEnum):
    DELETED = "DELETED"
    MISSING = "MISSING"
    RUNNING = "RUNNING"
