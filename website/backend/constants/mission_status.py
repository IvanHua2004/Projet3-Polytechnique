from enum import StrEnum


class MissionStatus(StrEnum):
    MOVING = "moving"
    STOPPED = "stopped"
    RETURNING = "returning"
    ERROR = "error"
