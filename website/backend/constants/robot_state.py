from enum import StrEnum

class RobotState(StrEnum):
    IDLE = "IDLE"
    MOVING = "MOVING"
    IDENTIFYING = "IDENTIFYING"
    RETURNING = "RETURNING"
    ERROR = "ERROR"
    OFFLINE = "OFFLINE"


# go2_msgs/RobotState numbers to contract names; EXPLORING is the contract's MOVING.
STATE_NAMES = {
    0: RobotState.IDLE,
    1: RobotState.MOVING,
    2: RobotState.RETURNING,
    3: RobotState.ERROR,
    4: RobotState.IDENTIFYING,
}
