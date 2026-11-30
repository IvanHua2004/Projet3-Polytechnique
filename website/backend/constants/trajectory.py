from enum import StrEnum

FOLLOW_TRAJECTORY_TYPE = "go2_msgs/srv/FollowTrajectory"
TRAJECTORY_STATUS_TYPE = "go2_msgs/msg/TrajectoryStatus"
MAX_WAYPOINTS = 50
TRAJECTORY_BLOCKED_EVENT = "TRAJECTORY_BLOCKED"


class TrajectoryStatus(StrEnum):
    IDLE = "IDLE"
    RUNNING = "RUNNING"
    SUCCEEDED = "SUCCEEDED"
    BLOCKED = "BLOCKED"
    CANCELED = "CANCELED"


TRAJECTORY_STATUS_NAMES = {
    0: TrajectoryStatus.IDLE,
    1: TrajectoryStatus.RUNNING,
    2: TrajectoryStatus.SUCCEEDED,
    3: TrajectoryStatus.BLOCKED,
    4: TrajectoryStatus.CANCELED,
}


class TrajectoryMode(StrEnum):
    WAYPOINTS = "WAYPOINTS"
    DESTINATION = "DESTINATION"
