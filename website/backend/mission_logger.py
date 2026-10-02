# Writes each robot state event of the current mission to logs/mission-<start date>.log

import os
import threading
from datetime import datetime

from constants.mission import MISSION_LOG_NAME_FORMAT, MISSION_LOGS_DIR


class MissionLogger:

    def __init__(self, logs_dir=MISSION_LOGS_DIR):
        self._logs_dir = logs_dir
        self._path = None
        self._lock = threading.Lock()

    @property
    def path(self):
        return self._path

    def start(self):
        os.makedirs(self._logs_dir, exist_ok=True)
        with self._lock:
            self._path = os.path.join(self._logs_dir, datetime.now().strftime(MISSION_LOG_NAME_FORMAT))

    def stop(self):
        with self._lock:
            self._path = None

    def log(self, robot_id, event):
        with self._lock:
            if self._path is None:
                return
            with open(self._path, "a") as file:
                file.write(f"{robot_id} : {event} {datetime.now().isoformat(timespec='seconds')}\n")
