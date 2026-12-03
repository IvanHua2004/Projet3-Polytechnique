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
# The debug log (R.C.1): every robot's state, battery, pose and distances, written to the backend's output and
# saved with its running mission at 1 Hz, in a JSON Lines file per mission, in a folder next to the database.
DEBUG_LOG_PERIOD_SEC = 1.0
DEBUG_LOG_FOLDER = "debug_logs"
DEBUG_LOG_EXTENSION = ".jsonl"
DEBUG_LOGGER_NAME = "debug_log"


class MissionKind(StrEnum):
    EXPLORATION = "EXPLORATION"
    PATROL = "PATROL"


class MissionDeletion(StrEnum):
    DELETED = "DELETED"
    MISSING = "MISSING"
    RUNNING = "RUNNING"
