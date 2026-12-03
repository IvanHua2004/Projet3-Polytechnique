from enum import StrEnum

class SocketEvent(StrEnum):
    STATE_UPDATE = "state_update"
    MAP_UPDATE = "map_update"
    ROBOT_POSITIONS = "robot_positions"
    BATTERY_UPDATE = "battery_update"
    OBSTACLES_UPDATE = "obstacles_update"
    MISSIONS_UPDATE = "missions_update"
    TRAJECTORY_UPDATE = "trajectory_update"
    SAFETY_ALERT = "safety_alert"
    PATROL_SNAPSHOT = "patrol_snapshot"
    COMMAND_PROGRESS = "command_progress"
    GEOFENCE_UPDATE = "geofence_update"
    SLOPE_UPDATE = "slope_update"
    SEMANTIC_OBJECTS_UPDATE = "semantic_objects_update"
    SIMULATION_RESET = "simulation_reset"
    # One round of the 1 Hz debug log (R.C.1): [{ missionId, samples }], only when a mission is running.
    DEBUG_LOG_UPDATE = "debug_log_update"
