"""Extension objects shared by main.py and the modules it imports.

socketio is created here, unbound, rather than in main.py, because the route
and event modules need to emit through it and main.py already imports them.
Holding it in a module neither side owns is what keeps that import from being a
cycle. main.py binds it to the app with init_app at startup.
"""

import threading
from typing import Any

from flask_socketio import SocketIO

from alert_logger import AlertLogger
from constants.server import ROBOT_IDS, ROSBRIDGE_HOST, ROSBRIDGE_PORT
from geofence import FleetGeofence
from mission_logger import MissionLogger
from robot_client import RobotClient

socketio: SocketIO = SocketIO()

robot_client: RobotClient = RobotClient(ROSBRIDGE_HOST, ROSBRIDGE_PORT, ROBOT_IDS)

mission_logger: MissionLogger = MissionLogger()

alert_logger: AlertLogger = AlertLogger()

obstacles: dict[str, dict[str, Any]] = {}
obstacles_lock: threading.Lock = threading.Lock()

geofence: FleetGeofence = FleetGeofence()
