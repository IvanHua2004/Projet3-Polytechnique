from enum import StrEnum

class SocketEvent(StrEnum):
    STATE_UPDATE = "state_update"
    BATTERY_UPDATE = "battery_update"
