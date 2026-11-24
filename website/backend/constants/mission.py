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


class MissionKind(StrEnum):
    EXPLORATION = "EXPLORATION"
    TRAJECTORY = "TRAJECTORY"
