"""Turns an operator's instruction, in French or English, into a plan of dashboard actions (R.F.21).

Claude only translates. Its answer must match PLAN_SCHEMA, the backend checks it
again with CommandPlanSchema, and nothing runs until the operator confirms it
(POST /api/command/execute, command_executor.py).
"""

import json
import logging
import os
import ssl

import anthropic
import certifi
from pydantic import ValidationError

from constants.command import (
    CLAUDE_MAX_RETRIES,
    CLAUDE_TIMEOUT_SEC,
    COMMAND_MAX_TOKENS,
    COMMAND_MODEL,
    FALLBACK_BETA,
    CommandAction,
    DashboardPage,
)
from constants.server import ROBOT_IDS
from schemas import CommandPlanSchema

logger = logging.getLogger(__name__)

NOT_UNDERSTOOD = "Instruction non comprise, reformulez-la."

SYSTEM_PROMPT = """You translate an operator's instruction for a fleet of Unitree Go2 robots into a plan.
The instruction is in French or English. Use only these actions:
- start_mission: the robots start exploring
- stop_mission: the robots stop at once
- return_to_base: the robots go back to their start position
- identify: the robots make a visible gesture to show which one they are
- wait: wait `seconds` before the next step
- open_page: show a dashboard page: home (accueil), robot_stats (Robot Stats), missions (Missions),
  history (Historique), maps (Cartes)
`robots` lists robot ids; an empty list means every robot. Robots are numbered in the order
given: the first one is "robot 1". Convert durations to seconds. Use 0 or "" for fields an
action does not use. If the instruction asks for something these actions cannot do, set
understood to false, leave steps empty and say why in summary. Write summary in the
instruction's language, as one short sentence the operator confirms."""

PLAN_SCHEMA = {
    "type": "object",
    "properties": {
        "understood": {"type": "boolean"},
        "summary": {"type": "string"},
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
    },
    "required": ["understood", "summary", "steps"],
    "additionalProperties": False,
}


class TranslationUnavailable(Exception):
    """Claude could not be reached, or refused the API key."""


_client = None


def configured():
    return bool(os.environ.get("ANTHROPIC_API_KEY"))


def interpret(text, robots):
    """Return {understood, summary, steps} for the instruction. The steps are checked, not run."""
    response = _ask_claude(text, robots)
    logger.info("Instruction %r: %s input and %s output tokens, stop reason %s", text,
                response.usage.input_tokens, response.usage.output_tokens, response.stop_reason)
    # refusal (from every model the request was routed to) or max_tokens: no usable plan.
    if response.stop_reason != "end_turn":
        return {"understood": False, "summary": NOT_UNDERSTOOD, "steps": []}

    answer = json.loads(next(block.text for block in response.content if block.type == "text"))
    if not answer["understood"]:
        return {"understood": False, "summary": answer["summary"], "steps": []}
    try:
        plan = CommandPlanSchema.model_validate({"steps": answer["steps"]})
    except ValidationError as error:
        logger.warning("Plan for %r refused: %s", text, error)
        return {"understood": False, "summary": NOT_UNDERSTOOD, "steps": []}
    return {"understood": True, "summary": answer["summary"], "steps": plan.model_dump(mode="json")["steps"]}


def _ask_claude(text, robots):
    try:
        return _claude().beta.messages.create(
            model=COMMAND_MODEL,
            max_tokens=COMMAND_MAX_TOKENS,
            betas=[FALLBACK_BETA],
            fallbacks="default",
            output_config={"effort": "low", "format": {"type": "json_schema", "schema": PLAN_SCHEMA}},
            system=SYSTEM_PROMPT,
            messages=[{"role": "user", "content": f"Robots: {json.dumps(robots)}\nInstruction: {text}"}],
        )
    except anthropic.AuthenticationError as error:
        raise TranslationUnavailable("Claude API key refused") from error
    except anthropic.APIStatusError as error:
        raise TranslationUnavailable(f"Claude API error {error.status_code}: {error.message}") from error
    except anthropic.APIConnectionError as error:
        raise TranslationUnavailable("Claude API unreachable") from error


def _claude():
    global _client
    if _client is None:
        # Under main.py's eventlet monkey patch, truststore (the SDK's default certificate
        # check) recurses forever on macOS. A plain context on certifi's bundle works.
        tls = ssl.create_default_context(cafile=certifi.where())
        _client = anthropic.Anthropic(timeout=CLAUDE_TIMEOUT_SEC, max_retries=CLAUDE_MAX_RETRIES,
                                      http_client=anthropic.DefaultHttpxClient(verify=tls))
    return _client
