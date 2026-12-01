import os
from enum import StrEnum

# Natural-language commands (R.F.21): a local model served by Ollama turns the
# operator's sentence into a plan. docker-compose.yml points OLLAMA_URL at its ollama service.
OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://localhost:11434")
OLLAMA_MODEL = os.environ.get("OLLAMA_MODEL", "qwen2.5:3b")
# On a CPU, the first request also loads the model into memory.
OLLAMA_TIMEOUT_SEC = 120.0
# Keeps the model loaded between instructions, so only the first one waits for the load.
OLLAMA_KEEP_ALIVE = "30m"
# A plan is about 150 tokens: this only stops a model that would ramble.
MAX_PLAN_TOKENS = 512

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
    ANALYSIS = "analysis"
    MAPS = "maps"


class CommandStatus(StrEnum):
    RUNNING = "running"
    DONE = "done"
    FAILED = "failed"
    CANCELLED = "cancelled"
    FINISHED = "finished"
