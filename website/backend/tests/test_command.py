"""Natural-language commands (R.F.21): translation, the two routes, and running a plan.

Ollama is replaced by a fake here; tests/test_command_live.py calls the real model.
"""

import json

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
from schemas import CommandPlanSchema

EXPLORE_THEN_RETURN = [
    {"action": "start_mission", "robots": [], "seconds": 0, "page": ""},
    {"action": "wait", "robots": [], "seconds": 120, "page": ""},
    {"action": "return_to_base", "robots": [], "seconds": 0, "page": ""},
]
INSTRUCTION = "Explore la pièce pendant deux minutes puis reviens à la base"


@pytest.fixture(autouse=True)
def no_cancelled_plan():
    command_executor._cancelled.clear()


def model_answers(monkeypatch, answer, done_reason="stop"):
    """Make Ollama answer this; return the instructions the translator sends it."""
    instructions = []
    response = {"message": {"role": "assistant", "content": answer if isinstance(answer, str) else json.dumps(answer)},
                "done_reason": done_reason, "prompt_eval_count": 900, "eval_count": 130}
    monkeypatch.setattr(nl_translator, "_ask_ollama",
                        lambda text, robots: instructions.append((text, robots)) or response)
    return instructions


def step(action, robots=(), seconds=0):
    return {"action": action, "robots": list(robots), "seconds": seconds, "page": ""}


def progress(socket):
    return [event["args"][0] for event in socket.get_received() if event["name"] == SocketEvent.COMMAND_PROGRESS]


# --- POST /api/command/interpret ---


def test_an_instruction_is_translated_into_a_checked_plan(client, monkeypatch):
    instructions = model_answers(monkeypatch, {"understood": True, "summary": "Je vais explorer 2 min.",
                                               "steps": EXPLORE_THEN_RETURN})

    response = client.post("/api/command/interpret", json={"text": INSTRUCTION})

    assert response.status_code == OK_CODE
    assert response.get_json() == {"understood": True, "summary": "Je vais explorer 2 min.",
                                   "steps": EXPLORE_THEN_RETURN}
    assert [text for text, _ in instructions] == [INSTRUCTION]


@pytest.mark.parametrize("instruction, steps, summary", nl_translator.EXAMPLES)
def test_each_example_shown_to_the_model_is_a_plan_the_backend_accepts(instruction, steps, summary):
    # The model copies the examples, so one the backend would refuse teaches it to fail.
    if steps:
        assert CommandPlanSchema.model_validate({"steps": steps})
    assert summary


def test_the_model_gets_only_each_robot_number_and_id(client, monkeypatch):
    instructions = model_answers(monkeypatch, {"understood": True, "summary": "", "steps": EXPLORE_THEN_RETURN})
    monkeypatch.setattr(extensions.robot_client, "robots",
                        lambda: [{"id": "go2_1", "state": "IDLE"}, {"id": "go2_2", "state": "EXPLORING"}])
    extensions.mission_logger.start(["go2_2"])

    client.post("/api/command/interpret", json={"text": INSTRUCTION})

    assert instructions[0][1] == [{"number": 1, "id": "go2_1"}, {"number": 2, "id": "go2_2"}]


def test_a_plan_starting_a_mission_while_one_runs_is_not_understood(client, monkeypatch):
    model_answers(monkeypatch, {"understood": True, "summary": "", "steps": EXPLORE_THEN_RETURN})
    monkeypatch.setattr(extensions.robot_client, "robots",
                        lambda: [{"id": "go2_1", "state": "IDLE"}, {"id": "go2_2", "state": "EXPLORING"}])
    extensions.mission_logger.start(["go2_2"])

    response = client.post("/api/command/interpret", json={"text": INSTRUCTION})

    assert response.get_json() == {"understood": False, "steps": [],
                                   "summary": "Une mission est déjà en cours (go2_2) : "
                                              "arrêtez-la avant d'en démarrer une autre."}


@pytest.mark.parametrize("steps", [
    [{"action": "open_page", "robots": [], "seconds": 0, "page": "missions"}],
    [step("stop_mission"), step("start_mission")],
])
def test_a_plan_that_starts_no_mission_over_the_running_one_is_kept(client, monkeypatch, steps):
    model_answers(monkeypatch, {"understood": True, "summary": "Affiche la page Missions.", "steps": steps})
    monkeypatch.setattr(extensions.robot_client, "robots",
                        lambda: [{"id": "go2_1", "state": "EXPLORING"}, {"id": "go2_2", "state": "EXPLORING"}])
    extensions.mission_logger.start(["go2_1", "go2_2"])

    response = client.post("/api/command/interpret", json={"text": "Va à la page missions"})

    assert response.get_json()["understood"] is True
    assert response.get_json()["steps"] == steps


@pytest.mark.parametrize("text, steps", [
    ("Arrête le robot 1", [step("stop_mission", ["go2_1"])]),
    ("Explore 30 s avec le robot n°2 puis arrête-le",
     [step("start_mission", ["go2_2"]), step("wait", seconds=30), step("stop_mission", ["go2_2"])]),
    ("Identify robots 1 and 2", [step("identify", ["go2_1", "go2_2"])]),
    ("Arrête go2_2", [step("stop_mission", ["go2_2"])]),
    ("Explore avec les robots 2 minutes", [step("start_mission"), step("wait", seconds=120)]),
    ("Démarre la mission", [step("start_mission")]),
])
def test_a_plan_on_the_robots_the_instruction_names_is_kept(client, monkeypatch, text, steps):
    model_answers(monkeypatch, {"understood": True, "summary": "ok", "steps": steps})

    assert client.post("/api/command/interpret", json={"text": text}).get_json()["steps"] == steps


@pytest.mark.parametrize("answer", [
    [step("start_mission", ["go2_2"], 30), step("stop_mission", ["go2_2"])],
    [step("start_mission", ["go2_2"], 30), step("wait"), step("stop_mission", ["go2_2"])],
    [step("start_mission", ["go2_2"], 30), step("wait", seconds=30), step("stop_mission", ["go2_2"])],
])
def test_a_duration_the_model_writes_on_the_mission_becomes_the_wait_after_it(client, monkeypatch, answer):
    model_answers(monkeypatch, {"summary": "ok", "steps": answer})

    body = client.post("/api/command/interpret",
                       json={"text": "Explore 30 secondes avec le robot 2 puis arrête-le"}).get_json()

    assert body["steps"] == [step("start_mission", ["go2_2"]), step("wait", seconds=30),
                             step("stop_mission", ["go2_2"])]


def test_a_duration_on_the_last_step_becomes_a_final_wait(client, monkeypatch):
    model_answers(monkeypatch, {"summary": "ok", "steps": [step("start_mission", seconds=120)]})

    body = client.post("/api/command/interpret", json={"text": "Explore 2 minutes"}).get_json()

    assert body["steps"] == [step("start_mission"), step("wait", seconds=120)]


@pytest.mark.parametrize("text, steps", [
    ("Continue la mission avec le robot 1", [step("start_mission")]),
    ("Arrête le robot 1", [step("stop_mission", ["go2_2"])]),
    ("Arrête le robot 1", [step("stop_mission", ["go2_1", "go2_2"])]),
])
def test_a_plan_on_other_robots_than_the_instruction_names_is_refused(client, monkeypatch, text, steps):
    model_answers(monkeypatch, {"understood": True, "summary": "ok", "steps": steps})

    body = client.post("/api/command/interpret", json={"text": text}).get_json()

    assert body == {"understood": False, "summary": nl_translator.NOT_UNDERSTOOD, "steps": []}


def test_a_robot_number_beyond_the_fleet_is_refused_before_the_model(client, monkeypatch):
    monkeypatch.setattr(nl_translator, "_ask_ollama", lambda *_: pytest.fail("the model must not be called"))

    body = client.post("/api/command/interpret", json={"text": "Arrête le robot 3"}).get_json()

    assert body["understood"] is False
    assert body["summary"] == "Ce robot n'existe pas : la flotte compte 2 robot(s)."


def test_an_instruction_the_actions_cannot_do_is_not_understood(client, monkeypatch):
    model_answers(monkeypatch, {"understood": False, "summary": "Je ne connais pas la cuisine.", "steps": []})

    body = client.post("/api/command/interpret", json={"text": "Va dans la cuisine"}).get_json()

    assert body == {"understood": False, "summary": "Je ne connais pas la cuisine.", "steps": []}


@pytest.mark.parametrize("answer, done_reason", [
    ({"understood": True, "summary": "", "steps": [{"action": "wait", "robots": [], "seconds": 0, "page": ""}]},
     "stop"),
    ({"understood": True, "summary": "", "steps": []}, "stop"),
    ({"understood": True, "summary": "", "steps": EXPLORE_THEN_RETURN}, "length"),
    ('{"understood": true, "summary": "", "steps": [', "stop"),
    ({"understood": True, "summary": ""}, "stop"),
])
def test_a_plan_that_cannot_run_is_not_understood(client, monkeypatch, answer, done_reason):
    model_answers(monkeypatch, answer, done_reason)

    body = client.post("/api/command/interpret", json={"text": INSTRUCTION}).get_json()

    assert body["understood"] is False
    assert body["steps"] == []


@pytest.mark.parametrize("body", [
    {}, [], {"text": ""}, {"text": "   "}, {"text": 3}, {"text": "a" * (MAX_INSTRUCTION_LENGTH + 1)},
])
def test_a_bad_instruction_is_refused_before_reaching_the_model(client, monkeypatch, body):
    monkeypatch.setattr(nl_translator, "_ask_ollama", lambda *_: pytest.fail("the model must not be called"))

    assert client.post("/api/command/interpret", json=body).status_code == BAD_REQUEST_CODE


def test_an_unreachable_ollama_answers_503_with_the_reason(client, monkeypatch):
    monkeypatch.setattr(nl_translator, "OLLAMA_URL", "http://127.0.0.1:9")  # nothing listens on port 9

    response = client.post("/api/command/interpret", json={"text": INSTRUCTION})

    assert response.status_code == COMMAND_UNAVAILABLE_CODE
    assert response.get_json()["message"] == "Ollama unreachable at http://127.0.0.1:9"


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


def test_the_analysis_page_can_be_opened(client, monkeypatch):
    plan = [{"action": "open_page", "robots": [], "seconds": 0, "page": "analysis"}]
    model_answers(monkeypatch, {"understood": True, "summary": "Affiche la page Analyses.", "steps": plan})

    body = client.post("/api/command/interpret", json={"text": "Ouvre les analyses"}).get_json()

    assert (body["understood"], body["steps"]) == (True, plan)


MIXED = "Commence une mission avec les robots puis je veux que le robot 1 revienne a la base apres 30s"


def test_a_plan_for_every_robot_then_one_robot_is_kept(client, monkeypatch):
    plan = [step("start_mission", ["go2_1", "go2_2"]), step("wait", seconds=30), step("return_to_base", ["go2_1"])]
    model_answers(monkeypatch, {"understood": True, "summary": "", "steps": plan})

    body = client.post("/api/command/interpret", json={"text": MIXED}).get_json()

    assert (body["understood"], body["steps"]) == (True, plan)


def test_a_plan_sending_every_robot_when_only_one_is_named_is_refused(client, monkeypatch):
    model_answers(monkeypatch, {"understood": True, "summary": "",
                                "steps": [step("start_mission", ["go2_1", "go2_2"])]})

    body = client.post("/api/command/interpret", json={"text": "Explore avec le robot 1"}).get_json()

    assert body["understood"] is False


@pytest.mark.parametrize("text, every_robot", [
    ("Commence avec les robots puis le robot 1", True),
    ("Tous les robots explorent, puis robot 2 revient", True),
    ("Start all robots then bring robot 1 back", True),
    ("Both robots explore", True),
    ("Arrête les robots 1 et 2", False),
    ("Explore avec le robot 1", False),
])
def test_an_instruction_about_every_robot_is_recognised(text, every_robot):
    assert bool(nl_translator.ALL_ROBOTS.search(text)) is every_robot
