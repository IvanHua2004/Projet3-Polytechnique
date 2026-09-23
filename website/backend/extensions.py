"""Extension objects shared by main.py and the modules it imports.

socketio is created here, unbound, rather than in main.py, because the route
and event modules need to emit through it and main.py already imports them.
Holding it in a module neither side owns is what keeps that import from being a
cycle. main.py binds it to the app with init_app at startup.
"""

from flask_socketio import SocketIO

socketio = SocketIO()
