# Stores every safety alert the robots raise in a TinyDB database, mission or not

import threading
from datetime import UTC, datetime

from tinydb import TinyDB

from constants.safety_alert import ALERT_DB_PATH, ALERTS_TABLE


def _now():
    # With its offset, so the dashboard can show it in local time: the backend's container runs in UTC.
    return datetime.now(UTC).isoformat(timespec="seconds")


class AlertLogger:

    def __init__(self, db_path=ALERT_DB_PATH):
        self._alerts = TinyDB(db_path, create_dirs=True, indent=2).table(ALERTS_TABLE)
        # TinyDB is not thread-safe.
        self._lock = threading.Lock()

    def log(self, robot_id, cause, distance, position=None):
        """Store an alert, dated now, and return it as the dashboard gets it.

        position is where the hazard is in the map, {x, y} in metres, or None.
        """
        entry = {"robot": robot_id, "cause": cause, "at": _now(), "distance": distance, "position": position}
        with self._lock:
            alert_id = self._alerts.insert(entry)
        return {"id": alert_id, **entry}

    def alerts(self, limit=None):
        """Return the most recent alerts first."""
        with self._lock:
            documents = self._alerts.all()
        newest_first = sorted(documents, key=lambda document: document.doc_id, reverse=True)
        return [{"id": document.doc_id, **document} for document in newest_first[:limit]]

    def count(self):
        with self._lock:
            return len(self._alerts)
