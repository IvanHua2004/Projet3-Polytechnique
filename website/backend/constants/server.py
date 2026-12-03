import logging
import os

import socket
import struct

HOST = "0.0.0.0"
PORT = 5050

CORS_ALLOWED_ORIGINS = "*"
ASYNC_MODE = "eventlet"

LOG_LEVEL = getattr(logging, os.environ.get("LOG_LEVEL", "INFO").upper(), logging.INFO)
LOG_FORMAT = "%(asctime)s %(levelname)s %(name)s: %(message)s"


def _default_gateway():
    if not os.path.exists("/.dockerenv"):
        return None
    try:
        with open("/proc/net/route") as f:
            for line in f.readlines()[1:]:
                fields = line.strip().split()
                if fields[1] == "00000000":
                    return socket.inet_ntoa(struct.pack("<L", int(fields[2], 16)))
    except Exception:
        return None


def _get_rosbridge_host():
    host = os.environ.get("ROSBRIDGE_HOST")
    if host and host != "host.docker.internal":
        return host
    gw = _default_gateway()
    if gw:
        return gw
    return host or "host.docker.internal"


# The robot's rosbridge; the default is this machine (see extra_hosts in docker-compose.yml).
ROSBRIDGE_HOST = _get_rosbridge_host()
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
# A robot offline this long leaves its mission, or it would stay open and refuse every new one.
MISSION_OFFLINE_TIMEOUT_SEC = 60.0
POSITIONS_PERIOD_SEC = 1.0
# The ground station sends a heartbeat every second to each robot
HEARTBEAT_PERIOD_SEC = 1.0
