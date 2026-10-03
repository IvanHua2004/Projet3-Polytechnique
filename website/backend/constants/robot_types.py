from enum import StrEnum

RobotId = str
RobotIds = list[RobotId]


# Mirrors go2_controller/algorithms.hpp.
class AlgorithmId(StrEnum):
    FRONTIER_EXPLORATION = "frontier_exploration"
