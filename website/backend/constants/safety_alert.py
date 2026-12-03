from enum import StrEnum

ALERT_TOPIC = "safety_alert"
ALERT_MESSAGE_TYPE = "go2_msgs/msg/SafetyAlert"

ALERT_DB_PATH = "data/alerts.json"
ALERTS_TABLE = "alerts"

# A mission's events are robot states: an alert among them carries this prefix.
ALERT_EVENT_PREFIX = "ALERT_"


class SafetyCause(StrEnum):
    CLIFF = "CLIFF"
    SENSOR_SILENT = "SENSOR_SILENT"
    FALLEN = "FALLEN"
    UNKNOWN = "UNKNOWN"


# The cause values of go2_msgs/msg/SafetyAlert.
CAUSE_NAMES = {
    0: SafetyCause.CLIFF,
    1: SafetyCause.SENSOR_SILENT,
    2: SafetyCause.FALLEN,
}
