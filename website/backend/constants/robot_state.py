from enum import StrEnum

class RobotState(StrEnum):
    NOT_READY = "NOT_READY"
    IDLE = "IDLE"
    STARTING = "STARTING"
    EXPLORING = "EXPLORING"
    IDENTIFYING = "IDENTIFYING"
    RETURNING = "RETURNING"
    NAVIGATING = "NAVIGATING"
    ERROR = "ERROR"
    OFFLINE = "OFFLINE"

STATE_NAMES = {
    0: RobotState.IDLE,
    1: RobotState.EXPLORING,
    2: RobotState.RETURNING,
    3: RobotState.ERROR,
    4: RobotState.IDENTIFYING,
    5: RobotState.STARTING,
    6: RobotState.NOT_READY,
    7: RobotState.NAVIGATING,
}

# A robot reporting one of these has left its mission. OFFLINE is not one: the link can come back
# with the robot still exploring. Only past MISSION_OFFLINE_TIMEOUT_SEC does it leave.
MISSION_END_STATES = {RobotState.IDLE, RobotState.ERROR}
