from enum import StrEnum

class SocketEvent(StrEnum):
    START_MISSION = "start_mission"
    STOP_MISSION = "stop_mission"
    STATE_UPDATE = "state_update"
