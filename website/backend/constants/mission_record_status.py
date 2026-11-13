from enum import StrEnum

class MissionRecordStatus(StrEnum):
    IN_PROGRESS = "inProgress"
    FINISHED = "finished"
    FAILED = "failed"
    INTERRUPTED = "interrupted"
