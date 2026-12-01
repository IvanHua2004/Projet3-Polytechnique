OK_CODE = 200
# Started, not finished: a natural-language plan runs in the background.
ACCEPTED_CODE = 202
NOT_IMPLEMENTED_CODE = 418
NOT_IMPLEMENTED_MESSAGE = "pas encore implémenté"
BAD_REQUEST_CODE = 400
NOT_FOUND_CODE = 404
# The backend's own configuration is unreadable, such as the patrol's checkpoint file.
SERVER_ERROR_CODE = 500

# No robot accepted: unknown robot, unknown algorithm, or a mission already
# running. Each robot's message says which.
MISSION_REFUSED_CODE = 409
# No robot could be reached, or answered in time.
ROBOT_UNAVAILABLE_CODE = 503
# Ollama could not be reached, or does not have the model yet.
COMMAND_UNAVAILABLE_CODE = 503
