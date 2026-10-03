from enum import StrEnum

class RobotState(StrEnum):
    IDLE = "IDLE"
    STARTING = "STARTING"
    EXPLORING = "EXPLORING"
    IDENTIFYING = "IDENTIFYING"
    RETURNING = "RETURNING"
    ERROR = "ERROR"
    OFFLINE = "OFFLINE"

STATE_NAMES = {
    0: RobotState.IDLE,
    1: RobotState.EXPLORING,
    2: RobotState.RETURNING,
    3: RobotState.ERROR,
    4: RobotState.IDENTIFYING,
    5: RobotState.STARTING,
}
