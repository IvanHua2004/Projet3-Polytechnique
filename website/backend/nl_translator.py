"""Turns an operator's instruction, in French or English, into a plan of dashboard actions (R.F.21).

A local model served by Ollama only translates. Its answer must match PLAN_SCHEMA,
the backend checks it again with CommandPlanSchema, and nothing runs until the
operator confirms it (POST /api/command/execute, command_executor.py).
"""

import json
import logging
import re
import urllib.error
import urllib.request

from constants.command import (
    MAX_PLAN_TOKENS,
    OLLAMA_KEEP_ALIVE,
    OLLAMA_MODEL,
    OLLAMA_TIMEOUT_SEC,
    OLLAMA_URL,
    CommandAction,
    DashboardPage,
)
from constants.mission import MISSION_ALREADY_RUNNING
from constants.server import ROBOT_IDS
from schemas import CommandPlanSchema

logger = logging.getLogger(__name__)

NOT_UNDERSTOOD = "Instruction non comprise, reformulez-la."
NO_SUCH_ROBOT = "Ce robot n'existe pas : la flotte compte"
# "robot 1", "robots 1 et 2", "robot n°2", "robots 1, 2 and 3"; not "les robots 2 minutes".
ROBOT_NUMBERS = re.compile(r"\brobots?\s*(?:n[°o]\s*)?(\d+(?:\s*(?:,|et|and|&)\s*\d+)*)(?!\d)"
                           r"(?!\s*(?:min|sec|s\b|h\b|heure|hour))", re.IGNORECASE)
# "les robots", "tous les robots", "all robots", "both robots"; not "les robots 1 et 2", which names them.
ALL_ROBOTS = re.compile(r"\b(?:les|tous\s+les|all(?:\s+the)?|the|both(?:\s+the)?|every)\s+robots?\b"
                        r"(?!\s*(?:n[°o]\s*)?\d)", re.IGNORECASE)

SYSTEM_PROMPT = """You translate an operator's instruction for a fleet of Unitree Go2 robots into a plan.
The instruction is in French or English. Use only these actions:
- start_mission: the robots start exploring (démarre, explore, commence la mission)
- stop_mission: the robots stop at once (arrête, stoppe)
- return_to_base: the robots go back to their start position (reviens, retourne à la base,
  ramène, bring back, come home)
- identify: the robots make a visible gesture to show which one they are (identifie, montre-toi)
- wait: wait `seconds` before the next step (attends, pendant)
- open_page: show a dashboard page (affiche, montre, ouvre): home (accueil), robot_stats (Robot Stats),
  missions (Missions), history (Historique), analysis (Analyses, statistiques des missions),
  maps (Cartes, carte)
  The dashboard opens the page itself, so open_page is always possible, with or without a mission.
  Example: "montre-moi la carte" gives one step {"action": "open_page", "robots": [], "seconds": 0, "page": "maps"}.
Never refuse because of a robot's state or battery: the robots check that themselves.
`robots` lists robot ids; an empty list means every robot. Each robot has a number: "robot 1"
(or "le robot 1") means the robot whose number is 1, and only that robot. Convert durations
to seconds. Use 0 or "" for fields an action does not use. If the instruction asks for
something these actions cannot do, leave steps empty and say why in summary. Write summary
in the instruction's language, as one short sentence the operator confirms."""

# The steps come first and the backend reads an empty plan as not understood: asked to decide
# `understood` before writing any step, the model refused about one valid instruction in four.
PLAN_SCHEMA = {
    "type": "object",
    "properties": {
        "steps": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": [action.value for action in CommandAction]},
                    "robots": {"type": "array", "items": {"type": "string", "enum": ROBOT_IDS}},
                    "seconds": {"type": "integer"},
                    "page": {"type": "string", "enum": [page.value for page in DashboardPage]},
                },
                "required": ["action", "robots", "seconds", "page"],
                "additionalProperties": False,
            },
        },
        "summary": {"type": "string"},
    },
    "required": ["steps", "summary"],
    "additionalProperties": False,
}



def _step(action, robots=(), seconds=0, page=DashboardPage.NONE):
    return {"action": action, "robots": list(robots), "seconds": seconds, "page": page}


# Exchanges sent before the instruction, as if the model had answered them. The 3B model follows
# examples far better than rules: with these, it keeps every step of a sequence and stops adding
# pages nobody asked for (22 of 23 test instructions right, against 17 with rules alone).
EXAMPLES = [
    # With a robot named: shown the same sequence for every robot, the model put an identify
    # step before "Explore 30 secondes avec le robot 2" and sent every robot exploring.
    ("Explorez 45 secondes avec le robot 1, puis ramène-le",
     [_step(CommandAction.START_MISSION, [ROBOT_IDS[0]]), _step(CommandAction.WAIT, seconds=45),
      _step(CommandAction.RETURN_TO_BASE, [ROBOT_IDS[0]])],
     "Le robot 1 explore 45 s puis revient à la base."),
    ("Send robot 1 back to its start", [_step(CommandAction.RETURN_TO_BASE, [ROBOT_IDS[0]])],
     "Robot 1 returns to its start position."),
    ("Ouvre les statistiques des robots", [_step(CommandAction.OPEN_PAGE, page=DashboardPage.ROBOT_STATS)],
     "Affiche la page Robot Stats."),
    ("Monte l'escalier", [], "Les robots ne peuvent pas monter un escalier : aucune action ne le permet."),
]


class TranslationUnavailable(Exception):
    """Ollama could not be reached, or does not have the model yet."""


def interpret(text, robots):
    """Return {understood, summary, steps} for the instruction. The steps are checked, not run."""
    named = _named_robots(text)
    if None in named:
        return {"understood": False, "summary": f"{NO_SUCH_ROBOT} {len(ROBOT_IDS)} robot(s).", "steps": []}
    # Only the numbers and ids: given the robots' state, the model refused page changes while a
    # mission ran, so the one-mission rule is checked below rather than left to it.
    numbered = [{"number": ROBOT_IDS.index(robot["id"]) + 1, "id": robot["id"]} for robot in robots]
    response = _ask_ollama(text, numbered)
    logger.info("Instruction %r: %s prompt and %s answer tokens, done reason %s", text,
                response.get("prompt_eval_count"), response.get("eval_count"), response.get("done_reason"))
    # "length": the answer was cut off, so its JSON is incomplete.
    if response.get("done_reason") != "stop":
        return {"understood": False, "summary": NOT_UNDERSTOOD, "steps": []}
    try:
        answer = json.loads(response["message"]["content"])
        if not answer["steps"]:
            return {"understood": False, "summary": answer["summary"], "steps": []}
        plan = CommandPlanSchema.model_validate({"steps": _durations_as_waits(answer["steps"])})
    except (ValueError, KeyError, TypeError) as error:  # ValidationError is a ValueError
        logger.warning("Plan for %r refused: %s", text, error)
        return {"understood": False, "summary": NOT_UNDERSTOOD, "steps": []}
    steps = plan.model_dump(mode="json")["steps"]
    # "les robots ... puis le robot 1": a step may then target every robot, the others only robot 1.
    if named and not _targets_only(steps, set(ROBOT_IDS) if ALL_ROBOTS.search(text) else named):
        logger.warning("Plan for %r refused: it does not target only %s: %s", text, sorted(named), steps)
        return {"understood": False, "summary": NOT_UNDERSTOOD, "steps": []}
    running = sorted(robot["id"] for robot in robots if robot.get("in_mission"))
    if running and _starts_before_stopping(steps):
        return {"understood": False, "summary": MISSION_ALREADY_RUNNING.format(robots=", ".join(running)), "steps": []}
    return {"understood": True, "summary": answer["summary"], "steps": steps}


def _named_robots(text):
    """The robot ids the instruction names ("robot 1", "robots 1 et 2", "go2_1"); None for a number with no robot."""
    numbers = [int(number) for group in ROBOT_NUMBERS.findall(text) for number in re.findall(r"\d+", group)]
    named = {ROBOT_IDS[number - 1] if 1 <= number <= len(ROBOT_IDS) else None for number in numbers}
    return named | {robot_id for robot_id in ROBOT_IDS if re.search(rf"\b{re.escape(robot_id)}\b", text)}


def _durations_as_waits(steps):
    """Move a duration the model wrote on another action onto the wait step after it.

    For "explore 30 secondes puis arrête", the model often writes start_mission with seconds 30
    and no wait (or a wait of 0 s), which would stop the robots at once.
    """
    fixed, carried = [], 0
    for step in steps:
        if not isinstance(step, dict) or not isinstance(step.get("seconds"), int):
            fixed.append(step)  # CommandPlanSchema refuses it
        elif step.get("action") == CommandAction.WAIT:
            fixed.append({**step, "seconds": step["seconds"] or carried})
            carried = 0
        else:
            if carried:
                fixed.append(_step(CommandAction.WAIT, seconds=carried))
            fixed.append({**step, "seconds": 0})
            carried = max(step["seconds"], 0)
    return fixed + ([_step(CommandAction.WAIT, seconds=carried)] if carried else [])


def _targets_only(steps, allowed):
    """Every robot step targets only robots among those allowed; an empty list means every robot."""
    robot_steps = [step for step in steps if step["action"] not in (CommandAction.WAIT, CommandAction.OPEN_PAGE)]
    return all(set(step["robots"] or ROBOT_IDS) <= allowed for step in robot_steps)


def _starts_before_stopping(steps):
    """A mission starts before any stop: _start_robots would refuse it, so the operator is told now."""
    for step in steps:
        if step["action"] == CommandAction.STOP_MISSION:
            return False
        if step["action"] == CommandAction.START_MISSION:
            return True
    return False


def _ask_ollama(text, robots):
    body = {
        "model": OLLAMA_MODEL,
        "messages": _messages(text, robots),
        # Ollama holds the model to this schema while it writes the answer.
        "format": PLAN_SCHEMA,
        "stream": False,
        "keep_alive": OLLAMA_KEEP_ALIVE,
        # temperature 0: the same instruction gives the same plan.
        "options": {"temperature": 0, "num_predict": MAX_PLAN_TOKENS},
    }
    request = urllib.request.Request(f"{OLLAMA_URL}/api/chat", data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=OLLAMA_TIMEOUT_SEC) as answer:
            return json.load(answer)
    except urllib.error.HTTPError as error:
        reason = _error_message(error)
        if error.code == 404:
            raise TranslationUnavailable(f"Model {OLLAMA_MODEL} not downloaded yet: {reason}") from error
        raise TranslationUnavailable(f"Ollama error {error.code}: {reason}") from error
    except (urllib.error.URLError, TimeoutError, ConnectionError) as error:
        raise TranslationUnavailable(f"Ollama unreachable at {OLLAMA_URL}") from error


def _messages(text, robots):
    fleet = [{"number": number, "id": robot_id} for number, robot_id in enumerate(ROBOT_IDS, start=1)]
    messages = [{"role": "system", "content": SYSTEM_PROMPT}]
    for instruction, steps, summary in EXAMPLES:
        answer = json.dumps({"steps": steps, "summary": summary}, ensure_ascii=False)
        messages += [_instruction_message(instruction, fleet), {"role": "assistant", "content": answer}]
    return messages + [_instruction_message(text, robots)]


def _instruction_message(text, robots):
    return {"role": "user", "content": f"Robots: {json.dumps(robots)}\nInstruction: {text}"}


def _error_message(error):
    try:
        return json.load(error).get("error", "")
    except ValueError:
        return ""
