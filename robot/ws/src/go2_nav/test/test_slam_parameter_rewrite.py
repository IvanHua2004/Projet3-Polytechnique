import importlib.util
import os

import yaml

HERE = os.path.dirname(__file__)
NAV2_PARAMS = os.path.join(HERE, "..", "config", "nav2_params.yaml")

_spec = importlib.util.spec_from_file_location(
    "go2_nav_slam_launch", os.path.join(HERE, "..", "launch", "slam.launch.py"))
slam_launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(slam_launch)


def _rewritten(tmp_path, source, scan="scan_nav"):
    destination = tmp_path / "rewritten.yaml"
    slam_launch._rewrite_robot_parameters(str(source), str(destination), "go2_1", scan)
    return yaml.safe_load(destination.read_text())


def _topics(mapping, path=()):
    """Yield (path, value) for every key named topic, however deep."""
    for key, value in mapping.items():
        if isinstance(value, dict):
            yield from _topics(value, path + (key,))
        elif key == "topic":
            yield path, value


def test_every_sensor_topic_nav2_reads_is_under_the_robot(tmp_path):
    """A relative topic in a costmap resolves under the costmap, not the robot.

    So every observation source has to come out absolute and namespaced, or
    that robot's Nav2 silently waits on a topic nobody publishes.
    """
    topics = list(_topics(_rewritten(tmp_path, NAV2_PARAMS)))
    assert topics
    for path, topic in topics:
        assert topic.startswith("/go2_1/"), ".".join(path)


def test_the_scan_goes_to_the_split_and_the_cloud_does_not(tmp_path):
    source = tmp_path / "source.yaml"
    source.write_text(yaml.safe_dump({"local_costmap": {"voxel_layer": {
        "scan": {"topic": "/scan"},
        "velodyne": {"topic": "/velodyne_points/points"},
    }}}))
    layer = _rewritten(tmp_path, source)["local_costmap"]["voxel_layer"]
    assert layer["scan"]["topic"] == "/go2_1/scan_nav"
    assert layer["velodyne"]["topic"] == "/go2_1/velodyne_points/points"


def test_a_relative_cloud_topic_is_made_absolute_too(tmp_path):
    source = tmp_path / "source.yaml"
    source.write_text(yaml.safe_dump(
        {"collision_monitor": {"velodyne": {"topic": "velodyne_points/points"}}}))
    rewritten = _rewritten(tmp_path, source, scan="scan")
    assert rewritten["collision_monitor"]["velodyne"]["topic"] == (
        "/go2_1/velodyne_points/points")


def _frames(mapping, path=()):
    """Yield (path, value) for every parameter naming a TF frame."""
    for key, value in mapping.items():
        if isinstance(value, dict):
            yield from _frames(value, path + (key,))
        elif "frame" in key and isinstance(value, str):
            yield path + (key,), value


def test_every_frame_nav2_uses_is_the_robots_own(tmp_path):
    """No frame may be left bare: none of them exists under a namespace.

    The one that slipped through was behavior_server's local_frame, and with it
    every recovery spin and backup failed on "robot pose is not available".
    """
    frames = list(_frames(_rewritten(tmp_path, NAV2_PARAMS)))
    assert frames
    for path, frame in frames:
        assert frame.startswith("go2_1/"), ".".join(path)
