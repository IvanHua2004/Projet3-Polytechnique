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
# One mission at a time: a second one would take the first one's robots out of its record.
MISSION_ALREADY_RUNNING = "Une mission est déjà en cours ({robots}) : arrêtez-la avant d'en démarrer une autre."
DEFAULT_BATTERY_THRESHOLD = 30.0
MIN_BATTERY_THRESHOLD = 0.0
MAX_BATTERY_THRESHOLD = 100.0
# ?ids= of DELETE /api/missions: digits and commas only, so an empty or malformed list never reads as
# "every mission".
MISSION_IDS_PATTERN = r"\d+(,\d+)*"

# How often a robot's battery and distance are saved while it is in a mission.
TELEMETRY_PERIOD_SEC = 5.0
# A robot standing still reports a pose that jitters: shorter moves are not counted as distance.
MIN_STEP_M = 0.05


class MissionKind(StrEnum):
    EXPLORATION = "EXPLORATION"
    PATROL = "PATROL"


class MissionDeletion(StrEnum):
    DELETED = "DELETED"
    MISSING = "MISSING"
    RUNNING = "RUNNING"
