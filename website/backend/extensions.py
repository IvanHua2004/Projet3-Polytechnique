"""Extension objects shared by main.py and the modules it imports.

socketio is created here, unbound, rather than in main.py, because the route
and event modules need to emit through it and main.py already imports them.
Holding it in a module neither side owns is what keeps that import from being a
cycle. main.py binds it to the app with init_app at startup.
"""

from flask_socketio import SocketIO

from constants.server import ROSBRIDGE_HOST, ROSBRIDGE_PORT
from robot_client import RobotClient

socketio = SocketIO()

# Created here for the same reason, but not connected: main.py connects it when
# the server starts, so importing the app, as the tests do, never reaches for a
# robot.
robot_client = RobotClient(ROSBRIDGE_HOST, ROSBRIDGE_PORT)
