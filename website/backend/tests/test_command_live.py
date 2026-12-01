"""The R.F.21 test instructions (Tests.pdf), sent to the real model through Ollama.

Skipped unless RUN_LIVE_OLLAMA_TESTS=1, since it needs the ollama service up with
its model downloaded (docker compose up). From website/backend:

    RUN_LIVE_OLLAMA_TESTS=1 python -m pytest tests/test_command_live.py -v -s

-s prints each summary, for the "observed" column.
"""

import os

import pytest

import nl_translator
from constants.command import CommandAction
from constants.server import ROBOT_IDS

pytestmark = pytest.mark.skipif(os.environ.get("RUN_LIVE_OLLAMA_TESTS") != "1",
                                reason="needs the ollama service: set RUN_LIVE_OLLAMA_TESTS=1")

ROBOTS = [{"id": "go2_1", "state": "IDLE", "battery": 90.0}, {"id": "go2_2", "state": "IDLE", "battery": 85.0}]
START, STOP, RETURN, IDENTIFY = ("start_mission", "stop_mission", "return_to_base", "identify")

# Each step as (action, robots, seconds, page); robots [] means every robot.
CASES = [
    ("Démarre la mission", [(START, [], 0, "")]),
    ("Start exploring with robot 1 only", [(START, ["go2_1"], 0, "")]),
    ("Explore la pièce pendant deux minutes puis reviens à la base",
     [(START, [], 0, ""), ("wait", [], 120, ""), (RETURN, [], 0, "")]),
    ("Stop everything now", [(STOP, [], 0, "")]),
    ("Arrête le robot 2", [(STOP, ["go2_2"], 0, "")]),
    ("Bring all the robots back home", [(RETURN, [], 0, "")]),
    ("Identifie le robot 1", [(IDENTIFY, ["go2_1"], 0, "")]),
    ("Which one is robot 2? Make it show itself", [(IDENTIFY, ["go2_2"], 0, "")]),
    ("Explore 30 secondes avec le robot 2 puis arrête-le",
     [(START, ["go2_2"], 0, ""), ("wait", [], 30, ""), (STOP, ["go2_2"], 0, "")]),
    ("Show me the mission history", [("open_page", [], 0, "history")]),
    ("Affiche la carte", [("open_page", [], 0, "maps")]),
    ("Start the mission and open the map", [(START, [], 0, ""), ("open_page", [], 0, "maps")]),
]
NOT_DOABLE = ["Va dans la cuisine", "Fais-moi un café"]
# While a mission runs, the model still translates; only starting a second one is refused.
IN_MISSION = [{**robot, "in_mission": True} for robot in ROBOTS]
DURING_MISSION = [
    ("Va à la page missions", [("open_page", [], 0, "missions")]),
    ("Montre-moi la carte", [("open_page", [], 0, "maps")]),
    ("Open the analysis", [("open_page", [], 0, "analysis")]),
    ("Arrête la mission", [(STOP, [], 0, "")]),
]


def shape(step):
    """Only what matters for the action: robots for robot actions, seconds for wait, page for open_page."""
    action = step["action"]
    robots = [] if action in (CommandAction.WAIT, CommandAction.OPEN_PAGE) else sorted(step["robots"])
    return (action, [] if robots == sorted(ROBOT_IDS) else robots,
            step["seconds"] if action == CommandAction.WAIT else 0,
            step["page"] if action == CommandAction.OPEN_PAGE else "")


@pytest.mark.parametrize("instruction, expected", CASES)
def test_a_valid_instruction_gives_the_expected_plan(instruction, expected):
    plan = nl_translator.interpret(instruction, ROBOTS)
    print(f"\n{instruction!r} -> {plan['summary']}")

    assert plan["understood"] is True
    assert [shape(step) for step in plan["steps"]] == expected


@pytest.mark.parametrize("instruction", NOT_DOABLE)
def test_an_instruction_the_robots_cannot_do_is_not_understood(instruction):
    plan = nl_translator.interpret(instruction, ROBOTS)
    print(f"\n{instruction!r} -> {plan['summary']}")

    assert plan["understood"] is False


@pytest.mark.parametrize("instruction, expected", DURING_MISSION)
def test_a_mission_running_does_not_stop_other_instructions(instruction, expected):
    plan = nl_translator.interpret(instruction, IN_MISSION)
    print(f"\n{instruction!r} -> {plan['summary']}")

    assert plan["understood"] is True
    assert [shape(step) for step in plan["steps"]] == expected


def test_a_second_mission_is_not_understood_while_one_runs():
    plan = nl_translator.interpret("Démarre la mission", IN_MISSION)
    print(f"\n'Démarre la mission' -> {plan['summary']}")

    assert plan["understood"] is False
