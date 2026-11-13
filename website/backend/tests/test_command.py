"""Natural-language commands (R.F.21): translation, the two routes, and running a plan.

Claude is replaced by a fake here; tests/test_command_live.py calls the real API.
"""

import json
from types import SimpleNamespace

import pytest

import api_routes
import command_executor
import extensions
import nl_translator
from constants.command import MAX_INSTRUCTION_LENGTH, MAX_PLAN_STEPS, CommandStatus
from constants.http_status import (
    ACCEPTED_CODE,
    BAD_REQUEST_CODE,
    COMMAND_UNAVAILABLE_CODE,
    MISSION_REFUSED_CODE,
    OK_CODE,
)
from constants.socket_event import SocketEvent
from main import app

EXPLORE_THEN_RETURN = [
    {"action": "start_mission", "robots": [], "seconds": 0, "page": ""},
    {"action": "wait", "robots": [], "seconds": 120, "page": ""},
    {"action": "return_to_base", "robots": [], "seconds": 0, "page": ""},
]
INSTRUCTION = "Explore la pièce pendant deux minutes puis reviens à la base"


@pytest.fixture(autouse=True)
def no_cancelled_plan():
    command_executor._cancelled.clear()


def claude_answers(monkeypatch, answer, stop_reason="end_turn"):
    """Make Claude answer this; return the requests the translator sends it."""
    requests = []
    response = SimpleNamespace(
        stop_reason=stop_reason,
        usage=SimpleNamespace(input_tokens=400, output_tokens=150),
        content=[SimpleNamespace(type="thinking", thinking=""),
                 SimpleNamespace(type="text", text=json.dumps(answer))],
    )
    fake = SimpleNamespace(beta=SimpleNamespace(messages=SimpleNamespace(
        create=lambda **request: requests.append(request) or response)))
    monkeypatch.setattr(nl_translator, "_claude", lambda: fake)
    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-key")
    return requests


def progress(socket):
    return [event["args"][0] for event in socket.get_received() if event["name"] == SocketEvent.COMMAND_PROGRESS]


# --- POST /api/command/interpret ---


def test_an_instruction_is_translated_into_a_checked_plan(client, monkeypatch):
    requests = claude_answers(monkeypatch, {"understood": True, "summary": "Je vais explorer 2 min.",
                                            "steps": EXPLORE_THEN_RETURN})

    response = client.post("/api/command/interpret", json={"text": INSTRUCTION})

    assert response.status_code == OK_CODE
    assert response.get_json() == {"understood": True, "summary": "Je vais explorer 2 min.",
                                   "steps": EXPLORE_THEN_RETURN}
    assert INSTRUCTION in requests[0]["messages"][0]["content"]


def test_an_instruction_the_actions_cannot_do_is_not_understood(client, monkeypatch):
    claude_answers(monkeypatch, {"understood": False, "summary": "Je ne connais pas la cuisine.", "steps": []})

    body = client.post("/api/command/interpret", json={"text": "Va dans la cuisine"}).get_json()

    assert body == {"understood": False, "summary": "Je ne connais pas la cuisine.", "steps": []}


@pytest.mark.parametrize("answer, stop_reason", [
    ({"understood": True, "summary": "", "steps": [{"action": "wait", "robots": [], "seconds": 0, "page": ""}]},
     "end_turn"),
    ({"understood": True, "summary": "", "steps": []}, "end_turn"),
    ({"understood": True, "summary": "", "steps": EXPLORE_THEN_RETURN}, "max_tokens"),
    ({"understood": True, "summary": "", "steps": EXPLORE_THEN_RETURN}, "refusal"),
])
def test_a_plan_that_cannot_run_is_not_understood(client, monkeypatch, answer, stop_reason):
    claude_answers(monkeypatch, answer, stop_reason)

    body = client.post("/api/command/interpret", json={"text": INSTRUCTION}).get_json()

    assert body["understood"] is False
    assert body["steps"] == []


@pytest.mark.parametrize("body", [
    {}, [], {"text": ""}, {"text": "   "}, {"text": 3}, {"text": "a" * (MAX_INSTRUCTION_LENGTH + 1)},
])
def test_a_bad_instruction_is_refused_before_reaching_claude(client, monkeypatch, body):
    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-key")
    monkeypatch.setattr(nl_translator, "_claude", lambda: pytest.fail("Claude must not be called"))

    assert client.post("/api/command/interpret", json=body).status_code == BAD_REQUEST_CODE


def test_without_an_api_key_the_instruction_answers_503(client, monkeypatch):
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)

    assert client.post("/api/command/interpret", json={"text": INSTRUCTION}).status_code == COMMAND_UNAVAILABLE_CODE


def test_an_unreachable_claude_answers_503_with_the_reason(client, monkeypatch):
    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-key")

    def unreachable(*_):
        raise nl_translator.TranslationUnavailable("Claude API unreachable")

    monkeypatch.setattr(nl_translator, "interpret", unreachable)

    response = client.post("/api/command/interpret", json={"text": INSTRUCTION})

    assert response.status_code == COMMAND_UNAVAILABLE_CODE
    assert response.get_json()["message"] == "Claude API unreachable"


# --- POST /api/command/execute ---


def test_a_confirmed_plan_starts_in_the_background(client, monkeypatch):
    started = []
    monkeypatch.setattr(command_executor, "start", lambda steps, actions: started.append(steps) or True)

    response = client.post("/api/command/execute", json={"steps": EXPLORE_THEN_RETURN})

    assert response.status_code == ACCEPTED_CODE
    assert started == [EXPLORE_THEN_RETURN]


@pytest.mark.parametrize("body", [
    None,
    {},
    {"steps": []},
    {"steps": [{"action": "start_mission", "robots": ["go2_9"], "seconds": 0, "page": ""}]},
    {"steps": [{"action": "wait", "robots": [], "seconds": 0, "page": ""}]},
    {"steps": [{"action": "wait", "robots": [], "seconds": "10", "page": ""}]},
    {"steps": [{"action": "open_page", "robots": [], "seconds": 0, "page": ""}]},
    {"steps": [{"action": "self_destruct", "robots": [], "seconds": 0, "page": ""}]},
    {"steps": [{"action": "identify", "robots": [], "seconds": 0, "page": "", "extra": 1}]},
    {"steps": [{"action": "identify", "robots": [], "seconds": 0, "page": ""}] * (MAX_PLAN_STEPS + 1)},
])
def test_a_bad_plan_is_refused_before_anything_runs(client, monkeypatch, body):
    monkeypatch.setattr(command_executor, "start", lambda *_: pytest.fail("nothing must run"))

    assert client.post("/api/command/execute", json=body).status_code == BAD_REQUEST_CODE


def test_a_second_plan_is_refused_while_one_runs(client, monkeypatch):
    monkeypatch.setattr(command_executor, "start", lambda *_: False)

    assert client.post("/api/command/execute", json={"steps": EXPLORE_THEN_RETURN}).status_code == MISSION_REFUSED_CODE


# --- Running a plan ---


def test_a_plan_runs_its_steps_in_order_and_records_the_mission(monkeypatch):
    calls, sleeps = [], []
    monkeypatch.setattr(extensions.robot_client, "start_mission",
                        lambda robot_id, algorithm_id: calls.append(("start", robot_id)) or (True, "ok"))
    monkeypatch.setattr(extensions.robot_client, "return_home",
                        lambda robot_id: calls.append(("return", robot_id)) or (True, "ok"))
    monkeypatch.setattr(extensions.socketio, "sleep", sleeps.append)
    socket = extensions.socketio.test_client(app)

    outcome = command_executor.run(EXPLORE_THEN_RETURN, api_routes._COMMAND_ACTIONS)

    assert outcome == CommandStatus.FINISHED
    assert calls == [("start", "go2_1"), ("start", "go2_2"), ("return", "go2_1"), ("return", "go2_2")]
    assert len(sleeps) == 120
    assert extensions.mission_logger.count() == 1
    assert [(event["step"], event["status"]) for event in progress(socket)] == [
        (0, "running"), (0, "done"), (1, "running"), (1, "done"), (2, "running"), (2, "done"), (None, "finished"),
    ]


def test_a_step_on_one_robot_reaches_only_that_robot(monkeypatch):
    identified = []
    monkeypatch.setattr(extensions.robot_client, "identify",
                        lambda robot_id: identified.append(robot_id) or (True, "ok"))
    steps = [{"action": "identify", "robots": ["go2_2"], "seconds": 0, "page": ""},
             {"action": "open_page", "robots": [], "seconds": 0, "page": "maps"}]

    assert command_executor.run(steps, api_routes._COMMAND_ACTIONS) == CommandStatus.FINISHED
    assert identified == ["go2_2"]


def test_a_step_no_robot_accepts_ends_the_plan(monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda *_: (False, "Mission already running"))
    monkeypatch.setattr(extensions.robot_client, "return_home", lambda _: pytest.fail("the plan must stop"))
    monkeypatch.setattr(extensions.socketio, "sleep", lambda _: pytest.fail("the plan must stop"))
    socket = extensions.socketio.test_client(app)

    assert command_executor.run(EXPLORE_THEN_RETURN, api_routes._COMMAND_ACTIONS) == CommandStatus.FAILED
    assert progress(socket)[-1] == {"step": None, "status": "failed",
                                    "message": "go2_1: Mission already running; go2_2: Mission already running"}


def test_stopping_the_mission_cancels_the_rest_of_the_plan(client, monkeypatch):
    monkeypatch.setattr(extensions.robot_client, "start_mission", lambda *_: (True, "ok"))
    monkeypatch.setattr(extensions.robot_client, "stop_mission", lambda _: (True, "ok"))
    monkeypatch.setattr(extensions.robot_client, "return_home", lambda _: pytest.fail("the plan was cancelled"))
    sleeps = []

    def operator_stops_during_the_wait(seconds):
        if not sleeps:
            client.post("/api/mission/stop")
        sleeps.append(seconds)

    monkeypatch.setattr(extensions.socketio, "sleep", operator_stops_during_the_wait)

    assert command_executor.run(EXPLORE_THEN_RETURN, api_routes._COMMAND_ACTIONS) == CommandStatus.CANCELLED
    assert len(sleeps) == 1
