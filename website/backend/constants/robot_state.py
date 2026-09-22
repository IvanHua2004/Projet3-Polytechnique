from enum import StrEnum

class RobotState(StrEnum):
    IDLE = "IDLE"
    MOVING = "MOVING"
    IDENTIFYING = "IDENTIFYING"
    RETURNING = "RETURNING"
    ERROR = "ERROR"
    OFFLINE = "OFFLINE"
