from enum import StrEnum

class MissionStatus(StrEnum):
    MOVING = "moving"
    STOPPED = "stopped"
    ERROR = "error"
