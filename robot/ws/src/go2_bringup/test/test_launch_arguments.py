import ast
import os

from go2_bringup.constants.launch_arguments import ROBOT_ARGUMENTS

HERE = os.path.dirname(__file__)
LAUNCH_DIR = os.path.join(HERE, "..", "launch")

ROSBRIDGE_ALLOWLIST_KEYS = (
    "services_glob",
    "topics_sub_glob",
    "topics_pub_glob",
    "params_glob",
)


def _parse_launch(filename):
    path = os.path.join(LAUNCH_DIR, filename)
    with open(path, encoding="utf-8") as handle:
        return ast.parse(handle.read(), filename=path)


def _declared_arguments(filename):
    """Return every DeclareLaunchArgument name in a launch file."""
    declared = set()
    for node in ast.walk(_parse_launch(filename)):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "DeclareLaunchArgument"
            and node.args
            and isinstance(node.args[0], ast.Constant)
        ):
            declared.add(node.args[0].value)
    return declared


def _rosbridge_allowlists(filename):
    """Extract the rosbridge glob strings passed by a launch file."""
    for node in ast.walk(_parse_launch(filename)):
        if not isinstance(node, ast.Dict):
            continue
        entries = {}
        for key, value in zip(node.keys, node.values):
            if isinstance(key, ast.Constant) and isinstance(value, ast.Constant):
                entries[key.value] = value.value
        if all(key in entries for key in ROSBRIDGE_ALLOWLIST_KEYS):
            return {key: entries[key] for key in ROSBRIDGE_ALLOWLIST_KEYS}
    raise AssertionError(f"No rosbridge allowlist dict found in {filename}")


def test_every_forwarded_robot_argument_is_declared_in_sim_and_robot():
    """Arguments forwarded from sim.launch.py must exist in both launches."""
    robot_declared = _declared_arguments("robot.launch.py")
    sim_declared = _declared_arguments("sim.launch.py")

    assert len(ROBOT_ARGUMENTS) == len(set(ROBOT_ARGUMENTS))
    assert set(ROBOT_ARGUMENTS) <= robot_declared
    assert set(ROBOT_ARGUMENTS) <= sim_declared


def test_exploration_forwarded_arguments_are_declared():
    """Arguments forwarded per robot in exploration.launch.py must be declared."""
    tree = _parse_launch("exploration.launch.py")
    exploration_robot_args = None
    for node in tree.body:
        if (
            isinstance(node, ast.Assign)
            and len(node.targets) == 1
            and isinstance(node.targets[0], ast.Name)
            and node.targets[0].id == "ROBOT_ARGUMENTS"
        ):
            exploration_robot_args = ast.literal_eval(node.value)
            break

    assert exploration_robot_args is not None
    assert set(exploration_robot_args) <= _declared_arguments("robot.launch.py")
    assert set(exploration_robot_args) <= _declared_arguments("exploration.launch.py")


def test_rosbridge_allowlists_match_and_never_allow_everything():
    """An empty string in rosbridge means allow everything; both launches must match."""
    sim_globs = _rosbridge_allowlists("sim.launch.py")
    exploration_globs = _rosbridge_allowlists("exploration.launch.py")

    assert sim_globs == exploration_globs
    for key, glob_value in sim_globs.items():
        assert glob_value.strip() != "", f"{key} must never be empty"
    assert sim_globs["params_glob"] == "'[]'"
