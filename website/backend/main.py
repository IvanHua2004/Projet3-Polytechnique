import eventlet

eventlet.monkey_patch()

import logging  # noqa: E402

from flask import Flask  # noqa: E402
from flask_cors import CORS  # noqa: E402

from api_routes import api  # noqa: E402
from constants.server import (  # noqa: E402
    ASYNC_MODE,
    CORS_ALLOWED_ORIGINS,
    HOST,
    LOG_FORMAT,
    LOG_LEVEL,
    PORT,
)
from extensions import socketio  # noqa: E402

# Imported for its side effect: the module body is what runs the @socketio.on
# decorators that register the event handlers. Nothing here uses the name.
import socket_events  # noqa: E402, F401

logging.basicConfig(level=LOG_LEVEL, format=LOG_FORMAT)
logger = logging.getLogger(__name__)

app = Flask(__name__)
CORS(app)

app.register_blueprint(api)
socketio.init_app(app, cors_allowed_origins=CORS_ALLOWED_ORIGINS, async_mode=ASYNC_MODE)


if __name__ == "__main__":
    logger.info("Starting backend on %s:%s", HOST, PORT)
    socketio.run(app, host=HOST, port=PORT)
