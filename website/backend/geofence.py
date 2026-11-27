# The fleet's safety zone (R.F.19), on disk so that a restarted backend gives it back to the robots

import threading

from tinydb import TinyDB

from constants.geofence import GEOFENCE_DB_PATH, GEOFENCE_TABLE


class FleetGeofence:

    def __init__(self, db_path=GEOFENCE_DB_PATH):
        self._table = TinyDB(db_path, create_dirs=True, indent=2).table(GEOFENCE_TABLE)
        stored = self._table.all()
        self._zone = stored[0].get("zone") if stored else None
        # Held while a zone is checked, sent and stored: every robot ends with the stored one.
        self.lock = threading.Lock()

    @property
    def zone(self):
        """{min, max} in the map frame, or None."""
        return self._zone

    def store(self, zone):
        self._zone = zone
        self._table.truncate()
        self._table.insert({"zone": zone})
