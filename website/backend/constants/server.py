import logging
import os

HOST = "0.0.0.0"
PORT = 5050

CORS_ALLOWED_ORIGINS = "*"
ASYNC_MODE = "eventlet"

LOG_LEVEL = logging.INFO
LOG_FORMAT = "%(asctime)s %(levelname)s %(name)s: %(message)s"

# The robot's rosbridge; the default is this machine (see extra_hosts in docker-compose.yml).
ROSBRIDGE_HOST = os.environ.get("ROSBRIDGE_HOST", "host.docker.internal")
ROSBRIDGE_PORT = int(os.environ.get("ROSBRIDGE_PORT", "9090"))
# Matches exploration.launch.py's default num_robots; a robot that is not launched shows OFFLINE.
ROBOT_IDS = os.environ.get("ROBOT_IDS", "go2_1,go2_2").split(",")

SERVICE_TIMEOUT_SEC = 5.0
# Above the robot's ready_timeout (60 s) and rosbridge's call timeout (70 s, sim.launch.py).
START_SERVICE_TIMEOUT_SEC = 75.0
CONNECT_TIMEOUT_SEC = 3.0
# Twisted's default backoff grows to an hour, leaving the dashboard on 503 long after a restart.
RECONNECT_MAX_DELAY_SEC = 5.0

# node_controller repeats robot_state every second; a robot silent for longer than this is OFFLINE.
OFFLINE_TIMEOUT_SEC = 3.0
OFFLINE_CHECK_PERIOD_SEC = 1.0
POSITIONS_PERIOD_SEC = 1.0
