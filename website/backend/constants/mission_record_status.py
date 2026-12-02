from enum import StrEnum


class MissionRecordStatus(StrEnum):
    STARTING = "starting"
    IN_PROGRESS = "inProgress"
    FINISHED = "finished"
    FAILED = "failed"
    INTERRUPTED = "interrupted"
