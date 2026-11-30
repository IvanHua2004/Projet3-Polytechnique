"""Extension objects shared by main.py and the modules it imports.

socketio is created here, unbound, rather than in main.py, because the route
and event modules need to emit through it and main.py already imports them.
Holding it in a module neither side owns is what keeps that import from being a
cycle. main.py binds it to the app with init_app at startup.
"""

from flask_socketio import SocketIO

from alert_logger import AlertLogger
from constants.server import ROBOT_IDS, ROSBRIDGE_HOST, ROSBRIDGE_PORT
from geofence import FleetGeofence
from mission_logger import MissionLogger
from path_planner import PathPlanner
from patrol_snapshots import SnapshotStore
from robot_client import RobotClient

socketio = SocketIO()

robot_client = RobotClient(ROSBRIDGE_HOST, ROSBRIDGE_PORT, ROBOT_IDS)

mission_logger = MissionLogger()

alert_logger = AlertLogger()

snapshot_store = SnapshotStore()

path_planner = PathPlanner()

obstacles = {}

geofence = FleetGeofence()
