SET_GEOFENCE_TYPE = "go2_msgs/srv/SetGeofence"
GEOFENCE_DB_PATH = "data/geofence.json"
GEOFENCE_TABLE = "geofence"

MIN_AREA_M2 = 4.0
# Robots need more than 1.4 m between opposite sides (twice go2_nav's GEOFENCE_ENTRY_DEPTH).
MIN_SIDE_M = 1.5
MAX_COORDINATE_M = 1000.0
# A 2 m side drawn as -6.1 to -4.1 measures 1.9999999999999996 m.
SIZE_TOLERANCE_M = 1e-6

# A robot that just started may refuse a zone until it is ready.
RESEND_ATTEMPTS = 10
RESEND_PERIOD_SEC = 3.0

GEOFENCE_LOCKED_MESSAGE = "La zone de sécurité est indisponible pendant le retour à la base"
