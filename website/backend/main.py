import io
import tarfile
from pathlib import Path

import docker
from docker.errors import APIError, NotFound
from flask import Flask, jsonify
from flask_cors import CORS

ROBOT_CONTAINER_NAME = "go2_robot"
DAEMON_LOCAL_PATH = Path(__file__).parent / "mission_daemon.py"
DAEMON_REMOTE_DIR = "/tmp"
DAEMON_REMOTE_PATH = f"{DAEMON_REMOTE_DIR}/mission_daemon.py"
MOVE_TRIGGER_FILE = "/tmp/mission_move_trigger"
STOP_TRIGGER_FILE = "/tmp/mission_stop_trigger"

app = Flask(__name__)
CORS(app)

docker_client = docker.from_env()

_daemon_confirmed_running = False


def _get_robot_container():
    return docker_client.containers.get(ROBOT_CONTAINER_NAME)


def _build_single_file_tar(local_path: Path) -> bytes:
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w") as tar:
        tar.add(local_path, arcname=local_path.name)
    return buffer.getvalue()


def _ensure_daemon_running(container) -> None:
    """Copies mission_daemon.py into the robot container and starts it if it
    isn't already running. Safe to call on every request - cheap once the
    module-level flag confirms it's up, since it skips the pgrep check.
    """
    global _daemon_confirmed_running
    if _daemon_confirmed_running:
        return

    exit_code, _ = container.exec_run(["pgrep", "-f", DAEMON_REMOTE_PATH])
    if exit_code == 0:
        _daemon_confirmed_running = True
        return

    container.put_archive(DAEMON_REMOTE_DIR, _build_single_file_tar(DAEMON_LOCAL_PATH))
    container.exec_run(
        [
            "bash",
            "-c",
            f"source /opt/ros/jazzy/setup.bash && "
            f"nohup python3 {DAEMON_REMOTE_PATH} > /tmp/mission_daemon.log 2>&1 &",
        ],
        detach=True,
    )
    _daemon_confirmed_running = True


def _touch_trigger(trigger_file: str):
    try:
        container = _get_robot_container()
    except NotFound:
        return jsonify(status="error", message=f"{ROBOT_CONTAINER_NAME} is not running"), 503

    try:
        _ensure_daemon_running(container)
        exit_code, output = container.exec_run(["touch", trigger_file])
    except APIError as exc:
        return jsonify(status="error", message=str(exc)), 502

    if exit_code != 0:
        return jsonify(status="error", message=output.decode(errors="replace")), 502

    return None


@app.route("/")
def hello_world():
    return "Hello world"


@app.route("/api/mission/start", methods=["POST"])
def start_mission():
    error = _touch_trigger(MOVE_TRIGGER_FILE)
    if error:
        return error
    return jsonify(status="moving")


@app.route("/api/mission/stop", methods=["POST"])
def stop_mission():
    error = _touch_trigger(STOP_TRIGGER_FILE)
    if error:
        return error
    return jsonify(status="stopped")


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5050)
