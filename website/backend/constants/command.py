from enum import StrEnum

# Natural-language commands (R.F.21): Claude turns the operator's sentence into a plan.
COMMAND_MODEL = "claude-opus-5-5"
# If the model declines a request, the API re-runs it on a fallback model within the same call.
FALLBACK_BETA = "server-side-fallback-2026-07-01"
# Caps what one translation can cost: the plan and the model's reasoning together.
COMMAND_MAX_TOKENS = 2000
CLAUDE_TIMEOUT_SEC = 30.0
CLAUDE_MAX_RETRIES = 1

MAX_INSTRUCTION_LENGTH = 300
MAX_PLAN_STEPS = 10
MAX_WAIT_SEC = 600


class CommandAction(StrEnum):
    START_MISSION = "start_mission"
    STOP_MISSION = "stop_mission"
    RETURN_TO_BASE = "return_to_base"
    IDENTIFY = "identify"
    WAIT = "wait"
    OPEN_PAGE = "open_page"


# The dashboard maps these to its routes. NONE for the steps that open no page.
class DashboardPage(StrEnum):
    NONE = ""
    HOME = "home"
    ROBOT_STATS = "robot_stats"
    MISSIONS = "missions"
    HISTORY = "history"
    MAPS = "maps"


class CommandStatus(StrEnum):
    RUNNING = "running"
    DONE = "done"
    FAILED = "failed"
    CANCELLED = "cancelled"
    FINISHED = "finished"
